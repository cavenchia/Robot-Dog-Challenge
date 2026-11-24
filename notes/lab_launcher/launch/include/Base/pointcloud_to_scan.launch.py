"""Flatten the Fast-LIO body-frame cloud into /scan.

Usage:
  ros2 launch lite3_launcher pointcloud_to_scan.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('lite3_launcher'), 'config', 'pointcloud_to_scan.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'scan_params_file', default_value=default_params,
            description='pointcloud_to_laserscan parameters'),
        DeclareLaunchArgument(
            'cloud_topic', default_value='/cloud_registered_body',
            description='Input PointCloud2 topic'),

        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            output='screen',
            parameters=[LaunchConfiguration('scan_params_file')],
            remappings=[
                ('cloud_in', LaunchConfiguration('cloud_topic')),
                ('scan', '/scan'),
            ],
        ),
    ])
