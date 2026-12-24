from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    robot_a = LaunchConfiguration('robot_a')
    robot_b = LaunchConfiguration('robot_b')

    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_a',
            default_value='waffle_1',
            description='First robot'
        ),

        DeclareLaunchArgument(
            'robot_b',
            default_value='waffle_2',
            description='Second robot'
        ),

        Node(
            package='warehouse_robot_control',
            executable='p2p_agent',
            name='robot_a_p2p_agent',
            arguments=[
                '--robot-id', robot_a,
                '--peer-id', robot_b
            ],
            output='screen'
        ),

        Node(
            package='warehouse_robot_control',
            executable='p2p_agent',
            name='robot_b_p2p_agent',
            arguments=[
                '--robot-id', robot_b,
                '--peer-id', robot_a
            ],
            output='screen'
        ),
    ])
