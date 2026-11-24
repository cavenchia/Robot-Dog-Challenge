"""Mux joystick and Nav2 velocity commands onto /cmd_vel.

Inputs and priorities are in config/twist_mux_topics.yaml.

Usage:
  ros2 launch lite3_launcher twist_mux.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('lite3_launcher'), 'config', 'twist_mux_topics.yaml')

    return LaunchDescription([
        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            output='screen',
            parameters=[config],
            remappings=[('cmd_vel_out', '/cmd_vel')],
        ),
    ])
