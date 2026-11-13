"""Headless run: fake Lite3 + fake Nav2 + the real detector, crossing manager and mission.

  ros2 launch lite3_crossing_sim sim_scenario.launch.py
  ros2 launch lite3_crossing_sim sim_scenario.launch.py scenario:=/path/to/scenario.yaml
"""

import json
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    sim_share = get_package_share_directory('lite3_crossing_sim')
    oc_share = get_package_share_directory('lite3_obstacle_crossing')
    scenario_path = LaunchConfiguration('scenario').perform(context) or \
        os.path.join(sim_share, 'config', 'scenario_course.yaml')
    with open(scenario_path) as f:
        sc = yaml.safe_load(f)
    world = json.dumps(sc['world'])
    mission_file = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
    yaml.safe_dump(sc['mission'], mission_file)
    mission_file.close()
    obstacles = os.path.join(oc_share, 'config', 'obstacles.yaml')
    extra = sc.get('crossing_params', {})
    optional = []
    if sc.get('override_script'):
        optional.append(Node(package='lite3_crossing_sim', executable='override_script',
                             output='screen',
                             parameters=[{'script': json.dumps(sc['override_script'])}]))
    return optional + [
        Node(package='lite3_crossing_sim', executable='fake_lite3', output='screen',
             parameters=[{'world': world, 'start': [float(v) for v in sc['start']],
                          **sc.get('sim_params', {})}]),
        Node(package='lite3_crossing_sim', executable='fake_nav2', output='screen',
             parameters=[{'world': world, **sc.get('nav_params', {})}]),
        Node(package='lite3_obstacle_crossing', executable='obstacle_detector', output='screen',
             parameters=[{'config_file': obstacles, 'cloud_topic': '/camera/depth/points',
                          **sc.get('detector_params', {})}]),
        Node(package='lite3_obstacle_crossing', executable='crossing_manager', output='screen',
             parameters=[{'config_file': obstacles, 'curtain_check': 'sim',
                          'curtain_truth': scenario_path, 'curtain_check_time': 1.0,
                          **extra}]),
        Node(package='lite3_obstacle_crossing', executable='mission_runner', output='screen',
             parameters=[{'config_file': obstacles, 'mission_file': mission_file.name,
                          **sc.get('mission_params', {})}],
             on_exit=Shutdown()),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value=''),
        OpaqueFunction(function=setup),
    ])
