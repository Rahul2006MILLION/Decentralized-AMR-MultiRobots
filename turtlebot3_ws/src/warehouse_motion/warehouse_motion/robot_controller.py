#!/usr/bin/env python3

import argparse
import subprocess
import time

import rclpy
from rclpy.node import Node


WORLD = "lightweight_warehouse"
WHEEL_SEPARATION = 0.287
WHEEL_SPEED = 0.15


def wheel_to_twist(left, right):
    return (
        (left + right) / 2.0,
        (right - left) / WHEEL_SEPARATION
    )


MOVEMENTS = {
    "forward": (0.15, 0.0),
    "backward": (-0.15, 0.0),
    "left": (0.0, 0.5),
    "right": (0.0, -0.5),

    "forward_left": (0.15, 0.5),
    "forward_right": (0.15, -0.5),
    "backward_left": (-0.15, 0.5),
    "backward_right": (-0.15, -0.5),

    "pivot_left_forward": wheel_to_twist(0.0, WHEEL_SPEED),
    "pivot_left_backward": wheel_to_twist(0.0, -WHEEL_SPEED),
    "pivot_right_forward": wheel_to_twist(WHEEL_SPEED, 0.0),
    "pivot_right_backward": wheel_to_twist(-WHEEL_SPEED, 0.0),

    "stop": (0.0, 0.0),
}


class WarehouseMotion(Node):

    def __init__(self):
        super().__init__("warehouse_motion_controller")

    def run_gz(self, command):
        result = subprocess.run(
            command,
            capture_output=True,
            text=True,
            timeout=5
        )

        if result.returncode != 0:
            raise RuntimeError(
                result.stderr.strip() or
                result.stdout.strip() or
                "Gazebo command failed"
            )

        return result.stdout.strip()

    def unpause(self):
        self.get_logger().info("Unpausing Gazebo physics")

        response = self.run_gz([
            "gz", "service",
            "-s", f"/world/{WORLD}/control",
            "--reqtype", "gz.msgs.WorldControl",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "3000",
            "--req", "pause: false"
        ])

        self.get_logger().info(f"Gazebo response: {response}")

        if "data: true" not in response:
            raise RuntimeError(
                f"Gazebo did not confirm physics unpause: {response}"
            )

    def send_velocity(self, robot_id, linear, angular):
        topic = f"/model/waffle_{robot_id}/cmd_vel"

        message = (
            f"linear: {{x: {linear}}}, "
            f"angular: {{z: {angular}}}"
        )

        self.run_gz([
            "gz", "topic",
            "-t", topic,
            "-m", "gz.msgs.Twist",
            "-p", message
        ])

    def execute(self, robot_ids, action, duration):
        linear, angular = MOVEMENTS[action]

        self.unpause()

        self.get_logger().info(
            f"Action={action}, robots={robot_ids}, duration={duration}s"
        )

        try:
            for robot_id in robot_ids:
                self.send_velocity(robot_id, linear, angular)
                self.get_logger().info(
                    f"Sent command to waffle_{robot_id}"
                )

            if action != "stop":
                time.sleep(duration)

        finally:
            for robot_id in robot_ids:
                self.send_velocity(robot_id, 0.0, 0.0)
                self.get_logger().info(
                    f"Stop command sent to waffle_{robot_id}"
                )


def main(args=None):
    parser = argparse.ArgumentParser(
        description="ROS 2 interface for Gazebo warehouse robots"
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
    node = WarehouseMotion()

    try:
        node.execute(robot_ids, options.action, options.duration)

    except KeyboardInterrupt:
        node.get_logger().warning("Interrupted by user")

    except (RuntimeError, subprocess.TimeoutExpired) as error:
        node.get_logger().error(str(error))
        raise SystemExit(1)

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
