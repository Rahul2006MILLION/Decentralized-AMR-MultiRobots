#!/usr/bin/env python3
"""
Two-robot intersection crossing over a direct peer-to-peer link (rclpy + Gazebo).

    python3 intersection_p2p.py --robots 1 2 --moves forward left

Needs start_warehouse.sh and start_robot_bridges.sh running in other terminals.

Every chosen robot gets its OWN process and its own ROS 2 node. The two nodes
send messages straight to each other's inbox topic (ROS 2 DDS has no broker or
master), and each node decides only for its own robot. The process you start by
hand only places the robots, launches the two agents and prints their logs. It
never decides who goes first.

How the crossing is agreed (class Crossing):
  1. CONNECT  Both agents greet each other. Nobody moves before both have heard
              each other.
  2. REQUEST  Near the intersection, an agent asks its peer for the crossing.
              The request (priority, time, robot number) is frozen when sent.
  3. GRANT    An agent grants the peer unless it holds the crossing itself or
              has an earlier-ranked request of its own. Both agents compare the
              same frozen values, so they always agree on the order. That is
              what breaks the "both wait for each other" deadlock.
              After granting, an agent may not enter until the peer releases.
  4. CROSS    An agent enters only while holding the peer's grant.
  5. RELEASE  Once physically out of the box it says so, and the peer may go.

Each message carries the sender's whole state and is repeated 10 times a second,
so lost or duplicated messages do no harm; old ones are dropped by number.
If the peer goes silent, a robot that has not entered stops at its stop line.
"""
import argparse
import itertools
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
import uuid

MOVES = ("forward", "left", "right")
ARMS = {"south": 90.0, "east": 180.0, "north": 270.0, "west": 0.0}  # heading when entering

PEER_TIMEOUT = 2.0      # s without a message before the peer counts as lost
CONNECT_TIMEOUT = 25.0  # s to find the peer before giving up
LOST_GIVE_UP = 20.0     # s to wait at the stop line for a lost peer
GAP = 0.6               # m between centres, behind a robot in the same lane
STUCK_TIMEOUT = 15.0    # s of driving without getting anywhere
ODOM_TIMEOUT = 2.0      # s without odometry before stopping


# --------------------------------------------------------------------------
# Peer-to-peer crossing agreement. No ROS in here, so it can be tested alone.
# --------------------------------------------------------------------------
class Crossing:
    APPROACH, REQUESTING, HOLDING, CLEARED = "APPROACH", "REQUESTING", "HOLDING", "CLEARED"

    def __init__(self, me, peer, priority=1, log=lambda text: None):
        self.me, self.peer, self.priority, self.log = me, peer, priority, log
        self.session = uuid.uuid4().hex[:8]
        self.seq = 0
        self.state = self.APPROACH
        self.request = None        # my frozen request: [-priority, time, robot number]
        self.granted_to = None     # session of the peer I have promised the crossing to
        self.peer_session = None
        self.peer_seq = -1
        self.peer_state = None
        self.peer_request = None
        self.peer_pose = None
        self.peer_hears_me = False
        self.done = self.peer_done = False      # parked at the exit
        self.last_heard = None
        self.contention_logged = False

    # ---- what my own robot does
    def ask(self, now):
        if self.state == self.APPROACH:
            self.state = self.REQUESTING
            self.request = [-self.priority, round(now, 1), self.me]
            self.log(f"REQUEST  asking robot {self.peer} for the intersection")
            self._decide()

    def clear(self):
        if self.state == self.HOLDING:
            self.state = self.CLEARED
            self.log(f"RELEASE  out of the intersection, telling robot {self.peer}")
            self._decide()

    # ---- what I know about the peer
    def connected(self):
        return self.peer_session is not None and self.peer_hears_me

    def peer_alive(self, now):
        return self.last_heard is not None and now - self.last_heard <= PEER_TIMEOUT

    def may_enter(self, now):
        """Holding the grant, and the peer is still there (or already finished)."""
        return self.state == self.HOLDING and (
            self.peer_alive(now) or self.peer_state == self.CLEARED)

    # ---- messages
    def message(self, pose=None):
        self.seq += 1
        return {"from": self.me, "to": self.peer, "session": self.session, "seq": self.seq,
                "hears": self.peer_session, "state": self.state, "request": self.request,
                "grant": self.granted_to, "pose": pose, "done": self.done}

    def receive(self, m, now):
        if m.get("from") != self.peer or m.get("to") != self.me:
            return
        if self.peer_session is None:
            self.peer_session = m["session"]
            self.log(f"CONNECT  found robot {self.peer}, direct link open")
        elif m["session"] != self.peer_session:
            return      # peer program restarted: its old promises are unknown, so stay safe
        if m["seq"] <= self.peer_seq:
            return      # duplicate or out of order
        self.peer_seq = m["seq"]
        self.last_heard = now
        self.peer_hears_me = self.peer_hears_me or m["hears"] == self.session
        self.peer_state, self.peer_request, self.peer_done = m["state"], m["request"], m["done"]
        self.peer_pose = m["pose"] or self.peer_pose

        # The peer has cleared: my promise to it is over.
        if self.granted_to and self.peer_state == self.CLEARED:
            self.granted_to = None
            self.log(f"FREE     robot {self.peer} has left the intersection")
        # The peer's grant is read BEFORE deciding on its request. A promise the
        # peer already made to me always wins over a request it made later.
        if (m["grant"] == self.session and self.state == self.REQUESTING
                and self.granted_to is None):
            self.state = self.HOLDING
            self.log(f"GRANTED  robot {self.peer} lets me go")
        self._decide()

    def _decide(self):
        """Grant the peer's request if it is the peer's turn."""
        if self.peer_state != self.REQUESTING or self.granted_to or self.state == self.HOLDING:
            return
        both = self.state == self.REQUESTING
        if both and not self.contention_logged:
            self.contention_logged = True
            first = self.me if self.request < self.peer_request else self.peer
            self.log(f"DEADLOCK RISK  both robots want the intersection; "
                     f"by the shared rule robot {first} goes first")
        if both and self.request < self.peer_request:
            return      # my turn first; the peer computes the same answer
        self.granted_to = self.peer_session
        self.log(f"YIELD    robot {self.peer} may cross"
                 + ("" if self.state == self.CLEARED else ", I wait"))


# --------------------------------------------------------------------------
# Geometry: keep to the right, approach -> stop line -> box -> exit
# --------------------------------------------------------------------------
class Route:
    STEP = 0.02

    def __init__(self, cx, cy, arm, move, lane, box, start, stop_gap):
        # Built for a robot heading +x through (0, 0), then turned to its arm.
        turn = math.radians(ARMS[arm])
        pts = [(-start + i * self.STEP, -lane) for i in range(int((start - box) / self.STEP))]
        self.s_stop = (len(pts) - 1) * self.STEP - stop_gap
        if move == "forward":
            pts += [(-box + i * self.STEP, -lane) for i in range(int(2 * box / self.STEP))]
            end, heading = (box, -lane), 0.0
        else:
            sign = 1 if move == "left" else -1
            r = box + sign * lane
            n = max(8, int(r * math.pi / 2 / self.STEP))
            pts += [(-box + r * math.sin(a), -lane + sign * r * (1 - math.cos(a)))
                    for a in (i * math.pi / 2 / n for i in range(n))]
            end, heading = (-box + r, -lane + sign * r), sign * math.pi / 2
        n_out = int((start - box) / self.STEP)
        self.i_box_end = len(pts)
        pts += [(end[0] + i * self.STEP * math.cos(heading),
                 end[1] + i * self.STEP * math.sin(heading)) for i in range(n_out + 1)]
        c, s = math.cos(turn), math.sin(turn)
        self.pts = [(cx + c * x - s * y, cy + s * x + c * y) for x, y in pts]
        self.s = [0.0]
        for a, b in zip(self.pts, self.pts[1:]):
            self.s.append(self.s[-1] + math.dist(a, b))
        self.s_clear = self.s[self.i_box_end] + stop_gap
        self.length = self.s[-1]
        self.start_pose = (*self.pts[0], turn)
        self.i = 0

    def progress(self, x, y):
        """Distance travelled along the route (only ever moves forward)."""
        window = range(self.i, min(self.i + 40, len(self.pts)))
        self.i = min(window, key=lambda k: math.dist(self.pts[k], (x, y)))
        return self.s[self.i]

    def distance_to(self, x, y):
        """Where a robot standing ahead of me in my lane is on my route, else None."""
        k = min(range(self.i, len(self.pts)), key=lambda k: math.dist(self.pts[k], (x, y)))
        return self.s[k] if k > self.i and math.dist(self.pts[k], (x, y)) < 0.3 else None

    def ahead(self, distance):
        """Point a given distance ahead; continues straight past the end."""
        k = self.i + int(distance / self.STEP)
        if k < len(self.pts):
            return self.pts[k]
        (ax, ay), (bx, by) = self.pts[-5], self.pts[-1]
        h, extra = math.atan2(by - ay, bx - ax), (k - len(self.pts) + 1) * self.STEP
        return bx + extra * math.cos(h), by + extra * math.sin(h)


def build_route(a, index):
    return Route(a.center[0], a.center[1], a.sides[index], a.moves[index],
                 a.lane, a.box, a.start, a.stop_gap)


# --------------------------------------------------------------------------
# One robot's agent (runs in its own process)
# --------------------------------------------------------------------------
def find_topic(node, robot, ending, wanted_types, override, timeout=10.0):
    """Find e.g. /waffle_1/cmd_vel for robot 1. Returns (name, type)."""
    has_number = re.compile(rf"(?<!\d)0*{robot}(?!\d)")
    end = time.monotonic() + timeout
    found = []
    while time.monotonic() < end:
        found = []
        for name, types in node.get_topic_names_and_types():
            kind = next((t for t in types if t in wanted_types), None)
            if override:
                match = name == override.format(n=robot)
            else:
                match = name.rstrip("/").endswith(ending) and has_number.search(name)
            if kind and match:
                found.append((name, kind))
        if found:
            return min(found, key=lambda f: len(f[0]))
        time.sleep(0.2)
    raise RuntimeError(f"no '{ending}' topic for robot {robot}. Is start_robot_bridges.sh running?")


def run_agent(a, index):
    import rclpy
    from geometry_msgs.msg import Twist, TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    me, peer = a.robots[index], a.robots[1 - index]
    route = build_route(a, index)
    t0 = time.monotonic()

    def log(text):
        sys.stdout.write(f"[{time.monotonic() - t0:6.1f}s] [robot {me}] {text}\n")
        sys.stdout.flush()

    stop_flag = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop_flag.set())
    # Our own signal handling, so ROS stays up long enough to send the final stop.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(f"intersection_agent_{me}")
    crossing = Crossing(me, peer, a.priority[index], log)

    # The peer-to-peer link: I own one inbox, and write straight into the peer's.
    outbox = node.create_publisher(String, f"/p2p/robot_{peer}/inbox", 10)

    def on_message(msg):
        try:
            crossing.receive(json.loads(msg.data), time.time())
        except (ValueError, KeyError, TypeError) as err:
            log(f"ignored a broken message: {err!r}")
    node.create_subscription(String, f"/p2p/robot_{me}/inbox", on_message, 10)

    cmd = None
    outcome = 1

    def drive(v, w):
        if cmd is None:
            return
        if cmd_type is Twist:
            m = Twist()
            body = m
        else:
            m = TwistStamped()
            m.header.stamp = node.get_clock().now().to_msg()
            body = m.twist
        body.linear.x, body.angular.z = float(v), float(w)
        cmd.publish(m)

    try:
        name, kind = find_topic(node, me, "cmd_vel",
                                ("geometry_msgs/msg/Twist", "geometry_msgs/msg/TwistStamped"),
                                a.cmd_topic)
        cmd_type = TwistStamped if kind.endswith("Stamped") else Twist
        cmd = node.create_publisher(cmd_type, name, 10)
        odom_name, _ = find_topic(node, me, "odom", ("nav_msgs/msg/Odometry",), a.odom_topic)
        odom = {"pose": None, "at": 0.0}

        def on_odom(m):
            q, p = m.pose.pose.orientation, m.pose.pose.position
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
            odom["pose"], odom["at"] = (p.x, p.y, yaw), time.monotonic()
        node.create_subscription(Odometry, odom_name, on_odom, qos_profile_sensor_data)
        log(f"driving {name}, reading {odom_name}")

        origin = None           # odometry reading at the known start position
        s = 0.0
        entered = done = waiting = lost = failed = False
        lost_since = None
        nearest = float("inf")
        v_now = 0.0
        next_send = 0.0
        finished_at = None
        best, best_at = 0.0, time.monotonic()
        both_done_at = 0.0
        started = time.monotonic()

        while not stop_flag.is_set():
            rclpy.spin_once(node, timeout_sec=0.02)
            now, mono = time.time(), time.monotonic()

            # --- where am I? start position + how far odometry has moved since
            pose = None
            if odom["pose"]:
                if origin is None:
                    origin = odom["pose"]
                sx, sy, sh = route.start_pose
                dx, dy = odom["pose"][0] - origin[0], odom["pose"][1] - origin[1]
                r = sh - origin[2]
                pose = (sx + math.cos(r) * dx - math.sin(r) * dy,
                        sy + math.sin(r) * dx + math.cos(r) * dy,
                        odom["pose"][2] + r)

            # --- talk to the peer, 10 times a second
            if mono >= next_send and not failed:
                next_send = mono + 0.1
                outbox.publish(String(data=json.dumps(
                    crossing.message([round(c, 3) for c in pose] if pose else None))))

            if failed:
                drive(0, 0)
                if mono - finished_at > 4 * PEER_TIMEOUT:
                    break
                continue
            if not crossing.connected() or pose is None:
                if mono - started > CONNECT_TIMEOUT:
                    log("STOP     no " + ("odometry" if pose is None else f"answer from robot {peer}")
                        + ", so I am not moving")
                    break
                continue

            if crossing.peer_pose and crossing.peer_alive(now):
                nearest = min(nearest, math.dist(crossing.peer_pose[:2], pose[:2]))

            # --- where am I on the route, and what may I do?
            s = max(s, route.progress(pose[0], pose[1]))
            if s >= route.s_stop - a.request_distance:
                if a.fail == me and crossing.state == crossing.APPROACH:
                    log("FAULT    simulated failure: link cut, robot stopped")
                    failed, finished_at = True, mono
                    outcome = 0
                    continue
                crossing.ask(now)
            if crossing.may_enter(now) and not entered and s > route.s_stop - 0.03:
                entered = True
                log("ENTER    crossing now")
            if entered and s >= route.s_clear:
                crossing.clear()
            # Both may leave by the same side: then keep a gap to the one in front.
            end = route.length
            if entered and crossing.peer_pose:
                front = route.distance_to(*crossing.peer_pose[:2])
                if front is not None:
                    end = min(end, front - GAP)
            parked_behind = end < route.length and crossing.peer_done and s >= route.s_clear
            if s >= (end if parked_behind else route.length) - 0.03 and not done:
                done = crossing.done = True
                finished_at = mono
                outcome = 0
                log(f"DONE     reached my exit; closest the robots came: {nearest:.2f} m")

            peer_finished = crossing.peer_state == crossing.CLEARED
            silent = not crossing.peer_alive(now) and not peer_finished
            if silent and not lost and not entered:
                lost, lost_since = True, mono
                log(f"LINK LOST  robot {peer} is silent, so I will not enter")
            elif lost and not silent:
                lost = False
                log(f"LINK BACK  hearing robot {peer} again")
            if lost and mono - lost_since > LOST_GIVE_UP:
                log("STOP     peer did not come back; staying safely outside the intersection")
                outcome = 2
                break

            # --- drive
            limit = end if entered or crossing.may_enter(now) else route.s_stop
            v_goal = 0.0
            if not done and mono - odom["at"] < ODOM_TIMEOUT:
                v_goal = min(a.speed, max(0.0, 1.2 * (limit - s)))
                if limit - s > 0.02:
                    v_goal = max(v_goal, 0.04)
            if s > best + 0.01 or v_goal == 0.0:
                best, best_at = s, mono
            elif mono - best_at > STUCK_TIMEOUT:
                log("STUCK    told to drive but not moving; stopping"
                    + (" INSIDE the intersection, so the peer keeps waiting" if entered else ""))
                break
            v_now = min(v_goal, v_now + 0.02)       # gentle start, immediate slow-down
            if (v_now < 0.01 and s >= route.s_stop - 0.05 and not entered and not waiting):
                waiting = True
                log("WAIT     stopped at my stop line")
            tx, ty = route.ahead(0.25)
            err = math.atan2(ty - pose[1], tx - pose[0]) - pose[2]
            err = math.atan2(math.sin(err), math.cos(err))
            drive(v_now, max(-1.2, min(1.2, 2 * v_now * math.sin(err) / 0.25)) if v_now else 0.0)

            # Keep the link up until the peer has parked too: it may still need my
            # grant, and it needs my position to keep its distance.
            if not (crossing.peer_done or not crossing.peer_alive(now)):
                both_done_at = mono
            if done and mono - max(finished_at, both_done_at) > 1.0:
                break
        if stop_flag.is_set() and outcome:
            log("STOP     interrupted")
    except RuntimeError as err:
        log(f"ERROR    {err}")
    finally:
        for _ in range(5):      # always leave the robot standing still
            drive(0, 0)
            time.sleep(0.05)
        node.destroy_node()
        rclpy.try_shutdown()
    return outcome


# --------------------------------------------------------------------------
# Starter: checks the simulation, places the robots, launches the two agents
# --------------------------------------------------------------------------
def gz(*args, timeout=15):
    try:
        return subprocess.run(["gz", *args], capture_output=True, text=True, timeout=timeout).stdout
    except FileNotFoundError:
        sys.exit("The 'gz' command was not found. Run: source /opt/ros/jazzy/setup.bash")
    except subprocess.TimeoutExpired:
        return ""


def find_world():
    for _ in range(3):
        m = re.search(r"^/world/([^/\s]+)/set_pose$", gz("service", "-l"), re.M)
        if m:
            return m.group(1)
    sys.exit("Gazebo is not running (or has no set_pose service). Start start_warehouse.sh first.")


def parse_text(text):
    """Gazebo's text output as nested {field: [values]} dictionaries."""
    root = {}
    stack = [root]
    for line in text.splitlines():
        line = line.strip()
        if line.endswith("{"):
            child = {}
            stack[-1].setdefault(line[:-1].strip(), []).append(child)
            stack.append(child)
        elif line == "}" and len(stack) > 1:
            stack.pop()
        elif ": " in line:
            key, value = line.split(": ", 1)
            stack[-1].setdefault(key, []).append(value.strip('"'))
    return root


def pose_of(item):
    """(x, y, yaw) of a scene item."""
    pose = item.get("pose", [{}])[0]
    p, q = pose.get("position", [{}])[0], pose.get("orientation", [{}])[0]
    x, y = (float(p.get(k, [0])[0]) for k in "xy")
    qx, qy, qz = (float(q.get(k, [0])[0]) for k in "xyz")
    qw = float(q.get("w", [1 if not q else 0])[0])
    return x, y, math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def read_scene(world):
    """Returns ({model: (x, y)}, [(model, x, y, yaw, half length, half width)])."""
    scene = parse_text(gz("service", "-s", f"/world/{world}/scene/info", "--reqtype",
                          "gz.msgs.Empty", "--reptype", "gz.msgs.Scene",
                          "--timeout", "10000", "--req", ""))
    models, shapes = {}, []

    def visit(model, parent, top):
        at = compose(parent, pose_of(model))
        for link in model.get("link", []):
            link_at = compose(at, pose_of(link))
            for visual in link.get("visual", []):
                shape = visual.get("geometry", [{}])[0]
                if "box" in shape:
                    size = shape["box"][0].get("size", [{}])[0]
                    half = [float(size.get(k, [1])[0]) / 2 for k in "xy"]
                elif "cylinder" in shape or "sphere" in shape:
                    half = [float((shape.get("cylinder") or shape["sphere"])[0]
                                  .get("radius", [1])[0])] * 2
                elif "mesh" in shape:
                    half = None         # size unknown
                else:
                    continue            # ground planes
                shapes.append((top, *compose(link_at, pose_of(visual)), half))
        for child in model.get("model", []):
            visit(child, at, top)
        return at

    for model in scene.get("model", []):
        name = model.get("name", ["?"])[0]
        models[name] = visit(model, (0, 0, 0), name)[:2]

    # The scene keeps the poses from when Gazebo started. Robots have moved
    # since, so take their positions from the live pose stream.
    live = parse_text(gz("topic", "-e", "-n", "1", "-t", f"/world/{world}/dynamic_pose/info"))
    live = {item["name"][0]: pose_of({"pose": [item]})[:2]
            for item in live.get("pose", []) if "name" in item}
    if not set(live) & set(models):
        sys.exit("Could not read where the robots are now. Is Gazebo paused? Press play and retry.")
    models.update({name: xy for name, xy in live.items() if name in models})
    return models, shapes


def exit_side(side, move):
    heading = ARMS[side] + {"forward": 0, "left": 90, "right": -90}[move]
    return {0: "east", 90: "north", 180: "west", 270: "south"}[heading % 360]


def blocked_arms(center, things, a, spare):
    """{side: names standing on that arm}. 'middle' is the crossing itself."""
    w, reach = a.lane + 0.3 + spare, a.start + 0.3
    mid, half = (reach + w) / 2, (reach - w) / 2
    areas = {"middle": (0, 0, w, w), "north": (0, mid, w, half), "south": (0, -mid, w, half),
             "east": (mid, 0, half, w), "west": (-mid, 0, half, w)}
    found = {side: set() for side in areas}
    for name, x, y, hx, hy in things:
        for side, (ax, ay, aw, ah) in areas.items():
            if (abs(x - center[0] - ax) < hx + aw - 0.001
                    and abs(y - center[1] - ay) < hy + ah - 0.001):
                found[side].add(name)
    return found


def paths_meet(sides, a):
    routes = [Route(0, 0, side, move, a.lane, a.box, a.start, a.stop_gap).pts[::5]
              for side, move in zip(sides, a.moves)]
    return any(math.dist(p, q) < 0.4 for p in routes[0] for q in routes[1])


def choose_place(models, shapes, a):
    """Fill in --center and --from where they were not given.

    Only the roads that the two robots really use must be free, so this also
    works at T-junctions between shelves.
    """
    fleet = {a.model.format(n=n) for n in range(1, 9)}
    chosen = {a.model.format(n=r) for r in a.robots}
    things, unknown = [], set()
    for name, x, y, yaw, half in shapes:
        if name in fleet:
            continue
        if half is None:
            unknown.add(name)
            half = (0.6, 0.6)
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        hx, hy = c * half[0] + s * half[1], s * half[0] + c * half[1]
        if hx > 4 and hy > 4:
            continue                    # floor or building shell
        things.append((name, x, y, hx, hy))
    things += [(n, x, y, 0.25, 0.25) for n, (x, y) in models.items() if n in fleet - chosen]
    if unknown:
        print(f"Note: size unknown for {', '.join(sorted(unknown)[:6])}; "
              "look at Gazebo before trusting the spot.")

    pairs = [tuple(a.sides)] if a.sides else list(
        itertools.permutations(("south", "east", "north", "west"), 2))
    if a.center:
        spots = [tuple(a.center)]
    else:
        xs = [e for t in things for e in (t[1] - t[3], t[1] + t[3])] or [0]
        ys = [e for t in things for e in (t[2] - t[4], t[2] + t[4])] or [0]
        middle = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
        spots = sorted(((x / 4, y / 4)
                        for x in range(math.floor(min(xs) * 4), math.ceil(max(xs) * 4) + 1)
                        for y in range(math.floor(min(ys) * 4), math.ceil(max(ys) * 4) + 1)),
                       key=lambda p: math.dist(p, middle))

    def in_the_way(spot, pair):
        used = {"middle", *pair, *(exit_side(s, m) for s, m in zip(pair, a.moves))}
        return set().union(*(blocked[spot][side] for side in used))

    # Prefer paths that really cross, then the middle of an aisle over its edge.
    for meet in (True, False):
        for spare in (0.7, 0.4, 0.0):
            blocked = {spot: blocked_arms(spot, things, a, spare) for spot in spots}
            for pair in (p for p in pairs if paths_meet(p, a) == meet):
                for spot in spots:
                    if a.ignore_blocking or not in_the_way(spot, pair):
                        return list(spot), list(pair)
    if a.center:
        sys.exit(f"The crossing at {spots[0]} is blocked by: "
                 f"{', '.join(sorted(in_the_way(spots[0], pairs[0])))}.\n"
                 "Choose another place with --center X Y, or leave --center out.")
    sys.exit("Found no free place for this crossing. Try other --moves, leave out --from, "
             "or move the other robots away.")


def place(world, model, pose, z):
    x, y, yaw = pose
    request = (f'name: "{model}", position: {{x: {x:.4f}, y: {y:.4f}, z: {z}}}, '
               f'orientation: {{z: {math.sin(yaw / 2):.6f}, w: {math.cos(yaw / 2):.6f}}}')
    reply = gz("service", "-s", f"/world/{world}/set_pose", "--reqtype", "gz.msgs.Pose",
               "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req", request)
    if "data: true" not in reply:
        sys.exit(f"Gazebo did not move {model} to its start position.")


def halt(robots, a):
    """Safety net: stop robots whose agent died without stopping them."""
    import rclpy
    from geometry_msgs.msg import Twist, TwistStamped
    rclpy.init()
    node = rclpy.create_node("intersection_halt")
    for robot in robots:
        try:
            name, kind = find_topic(node, robot, "cmd_vel", ("geometry_msgs/msg/Twist",
                                    "geometry_msgs/msg/TwistStamped"), a.cmd_topic, 3.0)
        except RuntimeError:
            continue
        kind = TwistStamped if kind.endswith("Stamped") else Twist
        pub = node.create_publisher(kind, name, 10)
        for _ in range(10):
            pub.publish(kind())
            time.sleep(0.05)
    node.destroy_node()
    rclpy.shutdown()


def start(a):
    world = find_world()
    names = [a.model.format(n=r) for r in a.robots]
    models, shapes = read_scene(world)
    for name in names:
        if name not in models:
            sys.exit(f"No model '{name}' in Gazebo. Models: {', '.join(sorted(models)) or 'none seen'}")
    a.center, a.sides = choose_place(models, shapes, a)
    print(f"Intersection centre: x={a.center[0]:g}, y={a.center[1]:g}")
    for robot, side, move in zip(a.robots, a.sides, a.moves):
        print(f"Robot {robot}: comes from the {side}, goes {move}, "
              f"leaves to the {exit_side(side, move)}")
    if not paths_meet(a.sides, a):
        print("Note: these two paths pass side by side without crossing. "
              "The robots still take turns; try --moves forward left for a real conflict.")
    halt(a.robots, a)
    # The robots start away from the intersection, so set them on its two roads.
    for i, name in enumerate(names):
        place(world, name, build_route(a, i).start_pose, a.z)
    time.sleep(1.5)
    print("Robots are in position. Starting one independent agent per robot.\n", flush=True)

    base = [sys.executable, "-u", os.path.abspath(__file__), *sys.argv[1:],
            "--center", *map(str, a.center), "--from", *a.sides]
    agents = [subprocess.Popen(base + ["--agent", str(i)]) for i in (0, 1)]
    signal.signal(signal.SIGTERM, lambda *_: [p.terminate() for p in agents])
    dead = set()
    while any(p.poll() is None for p in agents):
        try:
            time.sleep(0.1)
            for i, p in enumerate(agents):
                if p.poll() is not None and p.returncode < 0 and i not in dead:
                    dead.add(i)
                    print(f"[starter] robot {a.robots[i]}'s agent died; stopping its wheels", flush=True)
                    halt([a.robots[i]], a)
        except KeyboardInterrupt:       # the agents got Ctrl+C too and stop their robots
            pass
    codes = [p.returncode for p in agents]
    if codes == [0, 0] and a.fail is None:
        print("\nBoth robots crossed safely.")
    else:
        print("\nThe crossing did not complete for both robots; see the log above.")
    return 0 if codes == [0, 0] else 1


def parse(argv=None):
    p = argparse.ArgumentParser(
        description="Two robots cross an intersection, agreeing peer to peer who goes first.")
    p.add_argument("--robots", nargs=2, type=int, required=True, metavar=("A", "B"),
                   help="two different robots, 1 to 8")
    p.add_argument("--moves", nargs=2, choices=MOVES, default=["forward", "left"],
                   help="what each robot does at the intersection (default: forward left)")
    p.add_argument("--from", dest="sides", nargs=2, choices=list(ARMS),
                   help="the side each robot comes from (default: chosen to fit the place)")
    p.add_argument("--priority", nargs=2, type=int, default=[1, 1],
                   help="higher goes first when both ask (default: equal)")
    p.add_argument("--fail", type=int, help="simulate this robot's link failing before the crossing")
    p.add_argument("--center", nargs=2, type=float, metavar=("X", "Y"),
                   help="middle of the intersection (default: a free spot is found)")
    p.add_argument("--speed", type=float, default=0.22, help="m/s (default 0.22)")
    p.add_argument("--lane", type=float, default=0.35, help="distance from road centre line, m")
    p.add_argument("--box", type=float, default=0.8, help="half the size of the shared box, m")
    p.add_argument("--start", type=float, default=2.3, help="start distance from the centre, m")
    p.add_argument("--stop-gap", type=float, default=0.3, help="stop this far before the box, m")
    p.add_argument("--request-distance", type=float, default=0.6,
                   help="ask this far before the stop line, m")
    p.add_argument("--z", type=float, default=0.05, help="height used when placing robots, m")
    p.add_argument("--model", default="waffle_{n}", help="Gazebo model name ({n} = robot number)")
    p.add_argument("--cmd-topic", help="e.g. /waffle_{n}/cmd_vel (found automatically)")
    p.add_argument("--odom-topic", help="e.g. /waffle_{n}/odom (found automatically)")
    p.add_argument("--ignore-blocking", action="store_true", help="skip the free-space check")
    p.add_argument("--agent", type=int, choices=(0, 1), help=argparse.SUPPRESS)
    a = p.parse_args(argv)
    if a.robots[0] == a.robots[1]:
        p.error("choose two different robots")
    if not all(1 <= r <= 8 for r in a.robots):
        p.error("robots are numbered 1 to 8")
    if a.sides and a.sides[0] == a.sides[1]:
        p.error("the robots must come from different sides")
    if a.fail is not None and a.fail not in a.robots:
        p.error("--fail must be one of the chosen robots")
    if a.lane < 0.3 or a.box <= a.lane + 0.2 or not 0 < a.speed <= 0.26:
        p.error("need lane >= 0.3, box > lane + 0.2 and 0 < speed <= 0.26")
    if a.start < a.box + a.stop_gap + a.request_distance + 0.2:
        p.error("--start is too close to the intersection")
    return a


if __name__ == "__main__":
    args = parse()
    sys.exit(start(args) if args.agent is None else run_agent(args, args.agent))
