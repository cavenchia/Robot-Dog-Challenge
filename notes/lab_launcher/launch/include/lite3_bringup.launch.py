"""Lite3 base: Fast-LIO, odom_relay and pointcloud -> /scan.

Publishes /odom, odom -> base_link and /scan. Sensor drivers and static
TFs (base_link -> livox_frame, ...) come from the driver container.

Usage:
  ros2 launch lite3_launcher lite3_bringup.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    base_dir = os.path.join(
        get_package_share_directory('lite3_launcher'), 'launch', 'include', 'Base')

    def include(name):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(base_dir, name)))

    return LaunchDescription([
        include('fast_lio.launch.py'),
        include('odom_relay.launch.py'),
        include('pointcloud_to_scan.launch.py'),
    ])
