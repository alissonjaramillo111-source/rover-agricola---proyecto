from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rover_agricola',
            executable='simulator_node',
            output='screen'
        ),
        Node(
            package='rover_agricola',
            executable='odometry_node',
            output='screen'
        ),
        Node(
            package='rover_agricola',
            executable='obstacle_avoider',
            output='screen'
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen'
        ),
    ])
