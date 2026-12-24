import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class TwoRobotIntersection(Node):

    def __init__(self):
        super().__init__('two_robot_intersection')

        self.robot1_pub = self.create_publisher(
            Twist, '/model/waffle_1/cmd_vel', 10
        )

        self.robot2_pub = self.create_publisher(
            Twist, '/model/waffle_2/cmd_vel', 10
        )

        self.start_time = self.get_clock().now()
        self.phase = -1

        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info("Intersection simulation started")
        self.get_logger().info("Robot 1 has priority")
        self.get_logger().info("Robot 2 must wait")

    def publish_velocity(self, publisher, linear=0.0, angular=0.0):
        msg = Twist()
        msg.linear.x = linear
        msg.angular.z = angular
        publisher.publish(msg)

    def stop_both(self):
        self.publish_velocity(self.robot1_pub)
        self.publish_velocity(self.robot2_pub)

    def control_loop(self):

        elapsed = (
            self.get_clock().now() - self.start_time
        ).nanoseconds / 1e9

        # PHASE 1: Robot 1 approaches and crosses the intersection
        if elapsed < 24.0:

            if self.phase != 0:
                self.phase = 0
                self.get_logger().info(
                    "PHASE 1: Robot 1 moving north. Robot 2 WAITING."
                )

            self.publish_velocity(self.robot1_pub, linear=0.16)
            self.publish_velocity(self.robot2_pub)

        # PHASE 2: Robot 1 clears the intersection
        elif elapsed < 26.0:

            if self.phase != 1:
                self.phase = 1
                self.get_logger().info(
                    "PHASE 2: Robot 1 clearing intersection."
                )

            self.stop_both()

        # PHASE 3: Robot 2 gets permission to cross
        elif elapsed < 60.0:

            if self.phase != 2:
                self.phase = 2
                self.get_logger().info(
                    "PHASE 3: Robot 1 STOPPED. Robot 2 CROSSING."
                )

            self.publish_velocity(self.robot1_pub)
            self.publish_velocity(self.robot2_pub, linear=0.16)

        # PHASE 4: Simulation completed
        else:

            if self.phase != 3:
                self.phase = 3
                self.stop_both()

                self.get_logger().info(
                    "SIMULATION COMPLETE: Both robots stopped."
                )

                self.timer.cancel()


def main(args=None):

    rclpy.init(args=args)
    node = TwoRobotIntersection()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        try:
            node.stop_both()
        except Exception:
            pass

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
