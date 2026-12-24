import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import String
from nav_msgs.msg import Odometry


class P2PAgent(Node):

    def __init__(self, robot_id, peer_id):
        super().__init__(f'{robot_id}_p2p_agent')

        self.robot_id = robot_id
        self.peer_id = peer_id

        self.x = None
        self.y = None
        self.yaw = None
        self.linear_velocity = None
        self.angular_velocity = None

        self.peer_state = None
        self.last_peer_state = None
        self.last_heartbeat = None
        self.last_ack = None

        self.peer_online = False
        self.ack_received = False
        self.last_report = 0.0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20
        )

        self.heartbeat_pub = self.create_publisher(
            String, '/p2p/heartbeat', qos
        )
        self.ack_pub = self.create_publisher(
            String, '/p2p/ack', qos
        )
        self.state_pub = self.create_publisher(
            String, '/p2p/robot_state', qos
        )

        self.heartbeat_sub = self.create_subscription(
            String, '/p2p/heartbeat',
            self.heartbeat_callback, qos
        )
        self.ack_sub = self.create_subscription(
            String, '/p2p/ack',
            self.ack_callback, qos
        )
        self.state_sub = self.create_subscription(
            String, '/p2p/robot_state',
            self.state_callback, qos
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            f'/model/{robot_id}/odom',
            self.odom_callback,
            qos
        )

        self.heartbeat_timer = self.create_timer(
            0.5, self.publish_heartbeat
        )
        self.state_timer = self.create_timer(
            0.2, self.publish_state
        )
        self.monitor_timer = self.create_timer(
            0.5, self.monitor_peer
        )

        self.get_logger().info(
            f'{robot_id} started. Peer: {peer_id}'
        )

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation

        self.yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        self.linear_velocity = msg.twist.twist.linear.x
        self.angular_velocity = msg.twist.twist.angular.z

    def publish_heartbeat(self):
        msg = String()
        msg.data = json.dumps({
            'sender': self.robot_id,
            'timestamp': time.time()
        })
        self.heartbeat_pub.publish(msg)

    def heartbeat_callback(self, msg):
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return

        if data.get('sender') != self.peer_id:
            return

        self.last_heartbeat = time.monotonic()

        if not self.peer_online:
            self.peer_online = True
            self.get_logger().info(
                f'PEER ONLINE: {self.peer_id}'
            )

        ack = String()
        ack.data = json.dumps({
            'sender': self.robot_id,
            'target': self.peer_id,
            'timestamp': time.time()
        })
        self.ack_pub.publish(ack)

    def ack_callback(self, msg):
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return

        if (
            data.get('sender') == self.peer_id
            and data.get('target') == self.robot_id
        ):
            self.last_ack = time.monotonic()

            if not self.ack_received:
                self.ack_received = True
                self.get_logger().info(
                    f'BIDIRECTIONAL LINK VERIFIED: '
                    f'{self.robot_id} <-> {self.peer_id}'
                )

    def publish_state(self):
        if self.x is None:
            return

        msg = String()
        msg.data = json.dumps({
            'robot_id': self.robot_id,
            'x': self.x,
            'y': self.y,
            'yaw': self.yaw,
            'linear_velocity': self.linear_velocity,
            'angular_velocity': self.angular_velocity,
            'timestamp': time.time()
        })

        self.state_pub.publish(msg)

    def state_callback(self, msg):
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return

        if data.get('robot_id') != self.peer_id:
            return

        self.peer_state = data
        self.last_peer_state = time.monotonic()

    def monitor_peer(self):
        now = time.monotonic()

        heartbeat_alive = (
            self.last_heartbeat is not None
            and now - self.last_heartbeat < 2.0
        )

        state_alive = (
            self.last_peer_state is not None
            and now - self.last_peer_state < 2.0
        )

        if self.peer_online and not heartbeat_alive:
            self.peer_online = False
            self.ack_received = False
            self.get_logger().warning(
                f'PEER OFFLINE: {self.peer_id}'
            )

        if self.x is None or self.peer_state is None:
            return

        if not heartbeat_alive or not state_alive:
            return

        if now - self.last_report < 2.0:
            return

        self.last_report = now

        p = self.peer_state

        self.get_logger().info(
            f'\n--- P2P STATE EXCHANGE ---\n'
            f'{self.robot_id}: '
            f'({self.x:.2f}, {self.y:.2f})\n'
            f'{self.peer_id}: '
            f'({p["x"]:.2f}, {p["y"]:.2f})\n'
            f'Peer connection: CONNECTED\n'
            f'State exchange: ACTIVE'
        )


def main(args=None):
    rclpy.init(args=args)

    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument('--robot-id', required=True)
    parser.add_argument('--peer-id', required=True)

    parsed, _ = parser.parse_known_args()

    node = P2PAgent(parsed.robot_id, parsed.peer_id)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
