"""Relay Fast-LIO odometry as odom -> base_link.

Needs base_link -> livox_frame from the driver container and Fast-LIO
publishing /fastlio/odometry with its own TF disabled (publish.tf_en: false).

Usage:
  ros2 launch lite3_launcher odom_relay.launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='lite3_launcher',
            executable='odom_relay.py',
            name='odom_relay',
            output='screen',
            parameters=[{
                'input_topic': '/fastlio/odometry',
                'output_topic': '/odom',
                'odom_frame': 'odom',
                'base_frame': 'base_link',
                'lidar_frame': 'livox_frame',
                'lidar_init_frame': 'lidar_init',
                'publish_tf': True,
            }],
        ),
    ])
