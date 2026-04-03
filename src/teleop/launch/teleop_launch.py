import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',

        ),
        Node(
            package='teleop',
            executable='teleop',
            name='teleop',
            output='screen'
        )
    ])
