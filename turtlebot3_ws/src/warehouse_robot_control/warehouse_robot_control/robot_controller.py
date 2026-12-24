#!/usr/bin/env python3

import argparse
import subprocess
import time

import rclpy
from rclpy.node import Node


WORLD = "lightweight_warehouse"
WHEEL_SEPARATION = 0.287
WHEEL_SPEED = 0.15
PUBLISH_INTERVAL = 0.2


def wheel_velocities_to_twist(left, right):
    linear = (right + left) / 2.0
    angular = (right - left) / WHEEL_SEPARATION
    return linear, angular


MOVEMENTS = {
    "forward": (0.15, 0.0),
    "backward": (-0.15, 0.0),
    "left": (0.0, 0.5),
    "right": (0.0, -0.5),

    "forward_left": (0.15, 0.5),
    "forward_right": (0.15, -0.5),
    "backward_left": (-0.15, 0.5),
    "backward_right": (-0.15, -0.5),

    "pivot_left_forward": wheel_velocities_to_twist(0.0, WHEEL_SPEED),
    "pivot_left_backward": wheel_velocities_to_twist(0.0, -WHEEL_SPEED),
    "pivot_right_forward": wheel_velocities_to_twist(WHEEL_SPEED, 0.0),
    "pivot_right_backward": wheel_velocities_to_twist(-WHEEL_SPEED, 0.0),

    "stop": (0.0, 0.0),
}


class WarehouseRobotController(Node):

    def __init__(self):
        super().__init__("warehouse_robot_controller")

    def run_command(self, command):
        result = subprocess.run(
            command,
            capture_output=True,
            text=True,
            timeout=5
        )

        if result.returncode != 0:
            raise RuntimeError(
                result.stderr.strip() or "Gazebo command failed"
            )

        return result.stdout.strip()

    def unpause_physics(self):
        self.get_logger().info("Requesting Gazebo physics unpause...")

        output = self.run_command([
            "gz", "service",
            "-s", f"/world/{WORLD}/control",
            "--reqtype", "gz.msgs.WorldControl",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "3000",
            "--req", "pause: false"
        ])

        self.get_logger().info(
            f"Physics service response: {output}"
        )

    def send_velocity(self, robot_id, linear, angular):
        topic = f"/model/waffle_{robot_id}/cmd_vel"

        message = (
            f"linear: {{x: {linear}}}, "
            f"angular: {{z: {angular}}}"
        )

        self.run_command([
            "gz", "topic",
            "-t", topic,
            "-m", "gz.msgs.Twist",
            "-p", message
        ])

    def execute(self, robot_ids, action, duration):
        linear, angular = MOVEMENTS[action]

        self.unpause_physics()

        self.get_logger().info(
            f"Action: {action} | Robots: {robot_ids} | "
            f"Duration: {duration}s"
        )

        if action == "stop":
            for robot_id in robot_ids:
                self.send_velocity(robot_id, 0.0, 0.0)

            self.get_logger().info("Stop commands sent.")
            return

        start_time = time.monotonic()
        next_publish = start_time

        try:
            while time.monotonic() - start_time < duration:

                for robot_id in robot_ids:
                    self.send_velocity(
                        robot_id,
                        linear,
                        angular
                    )

                next_publish += PUBLISH_INTERVAL

                remaining = next_publish - time.monotonic()

                if remaining > 0:
                    time.sleep(remaining)
                else:
                    next_publish = time.monotonic()

        finally:
            self.get_logger().info(
                "Sending stop commands to selected robots..."
            )

            for robot_id in robot_ids:
                self.send_velocity(robot_id, 0.0, 0.0)

            self.get_logger().info("Movement completed.")


def main(args=None):

    parser = argparse.ArgumentParser(
        description="Gazebo-native warehouse robot controller"
    )

    parser.add_argument(
        "--robot",
        required=True,
        help="Robot ID 1-8 or all"
    )

    parser.add_argument(
        "--action",
        required=True,
        choices=list(MOVEMENTS.keys())
    )

    parser.add_argument(
        "--duration",
        type=float,
        default=1.0
    )

    options = parser.parse_args()

    if options.duration <= 0:
        parser.error("Duration must be greater than zero")

    if options.robot == "all":
        robot_ids = list(range(1, 9))
    else:
        try:
            robot_id = int(options.robot)

            if robot_id not in range(1, 9):
                raise ValueError

            robot_ids = [robot_id]

        except ValueError:
            parser.error("Robot must be 1-8 or all")

    rclpy.init(args=args)

    controller = WarehouseRobotController()

    try:
        controller.execute(
            robot_ids,
            options.action,
            options.duration
        )

    except (RuntimeError, subprocess.TimeoutExpired) as error:
        controller.get_logger().error(str(error))
        raise SystemExit(1)

    except KeyboardInterrupt:
        controller.get_logger().warning(
            "Interrupted. Sending stop commands."
        )

        for robot_id in robot_ids:
            try:
                controller.send_velocity(robot_id, 0.0, 0.0)
            except Exception as error:
                controller.get_logger().error(str(error))

    finally:
        controller.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
