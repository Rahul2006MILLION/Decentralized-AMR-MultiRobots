#!/usr/bin/env bash
set -e

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

source /opt/ros/jazzy/setup.bash
source "$PROJECT_DIR/turtlebot3_ws/install/setup.bash"

echo "Starting ROS 2 <-> Gazebo bridges..."

ARGS=()

for i in {1..8}; do
    ARGS+=("/model/waffle_${i}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist")
    ARGS+=("/model/waffle_${i}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry")
done

exec ros2 run ros_gz_bridge parameter_bridge "${ARGS[@]}"
