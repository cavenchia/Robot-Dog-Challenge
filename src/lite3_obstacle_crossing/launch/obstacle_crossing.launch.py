"""Bring up the detector and crossing manager (and optionally a mission).

  ros2 launch lite3_obstacle_crossing obstacle_crossing.launch.py
  ros2 launch lite3_obstacle_crossing obstacle_crossing.launch.py mission:=/path/to/mission.yaml
  ros2 launch lite3_obstacle_crossing obstacle_crossing.launch.py dry_run:=true

Start Nav2 (lite3_launcher) first.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('lite3_obstacle_crossing')
    obstacles = LaunchConfiguration('obstacles')
    params = LaunchConfiguration('params')
    mission = LaunchConfiguration('mission')
    common = {'config_file': obstacles}
    return LaunchDescription([
        DeclareLaunchArgument('obstacles', default_value=os.path.join(share, 'config', 'obstacles.yaml')),
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'robot_params.yaml')),
        DeclareLaunchArgument('mission', default_value=''),
        DeclareLaunchArgument('dry_run', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='lite3_obstacle_crossing', executable='obstacle_detector', output='screen',
             parameters=[params, common,
                         {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}]),
        Node(package='lite3_obstacle_crossing', executable='crossing_manager', output='screen',
             parameters=[params, common,
                         {'dry_run': ParameterValue(LaunchConfiguration('dry_run'), value_type=bool),
                          'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}]),
        Node(package='lite3_obstacle_crossing', executable='mission_runner', output='screen',
             condition=IfCondition(PythonExpression(["'", mission, "' != ''"])),
             parameters=[params, common, {'mission_file': mission,
                                          'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}]),
    ])
