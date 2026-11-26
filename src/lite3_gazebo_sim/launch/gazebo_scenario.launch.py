"""Gazebo run: Lite3 in a stairs + terrain box world with simulated Mid-360 and Gemini 335 clouds,
and the real detector, crossing manager and mission runner.

  ros2 launch lite3_gazebo_sim gazebo_scenario.launch.py                       # course layout
  ros2 launch lite3_gazebo_sim gazebo_scenario.launch.py scenario:=/tmp/layout_7.yaml
  ros2 launch lite3_gazebo_sim gazebo_scenario.launch.py gui:=true             # with the Gazebo window
  ros2 launch lite3_gazebo_sim gazebo_scenario.launch.py gui:=true rviz:=true  # and RViz (clouds, costmap)
  ros2 launch lite3_gazebo_sim gazebo_scenario.launch.py nav:=ground_truth     # fake_nav2 on the true map

nav:=live (default) plans on the Mid-360 + Gemini clouds; nav:=ground_truth uses fake_nav2.
nav:=nav2 runs the real stack from lite3_navigation instead: slam_toolbox mapping from scratch
(map -> odom comes from SLAM, not the sim) and Nav2 with MPPI, Smac 2D and the collision monitor.
detector_clouds:=/camera/depth/points,/livox/points (default) feeds the detector both clouds.
depth_snapshot:=/camera/depth/points (env LITE3_DEPTH_SNAPSHOT) with detector_clouds:=/livox/points:
the depth cloud only during the mission's cell stops (the real dog's depth snapshot mode).
color_camera:=false (env LITE3_COLOR_CAMERA=false) leaves out the colour camera
(/camera/color/image_raw/compressed + camera_info, JPEG-encoded only while someone subscribes).
mission:=false starts everything except the mission runner (drive it yourself / send actions).
"""

import json
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable, Shutdown, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from lite3_gazebo_sim.sdf_world import build_world_sdf


def setup(context):
    share = get_package_share_directory('lite3_gazebo_sim')
    oc_share = get_package_share_directory('lite3_obstacle_crossing')
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    color_camera = lc('color_camera').lower() == 'true'
    scenario_path = lc('scenario') or os.path.join(share, 'config', 'scenario_course_gz.yaml')
    with open(scenario_path) as f:
        sc = yaml.safe_load(f)
    tmp = tempfile.mkdtemp(prefix='lite3_gz_')
    world_file = os.path.join(tmp, 'world.sdf')
    with open(world_file, 'w') as f:
        f.write(build_world_sdf(sc, color_camera=color_camera))
    mission_file = os.path.join(tmp, 'mission.yaml')
    with open(mission_file, 'w') as f:
        yaml.safe_dump(sc['mission'], f)
    world = json.dumps(sc['world'])
    obstacles = os.path.join(oc_share, 'config', 'obstacles.yaml')
    gui = lc('gui').lower() == 'true'
    nav = lc('nav')
    drone = lc('drone').lower() == 'true' and nav == 'nav2'
    sim_params = dict(sc.get('sim_params', {}))
    if nav == 'nav2':
        # SLAM owns map -> odom. odom = world frame, so the SLAM map starts aligned with the
        # ground truth the practice scoring uses; leg-odometry error is kept for SLAM to correct.
        sim_params.update(publish_map_odom=False, map_to_odom=[0.0, 0.0, 0.0])
    clouds = [c.strip() for c in (lc('detector_cloud') or lc('detector_clouds')).split(',')
              if c.strip()]
    gz_cmd = ['ign', 'gazebo', '-r', world_file] if gui else \
        ['ign', 'gazebo', '-s', '-r', '--headless-rendering', world_file]

    actions = [
        SetEnvironmentVariable('IGN_GAZEBO_SYSTEM_PLUGIN_PATH',
                               os.path.join(get_package_prefix('lite3_gazebo_sim'), 'lib') + ':'
                               + os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', '')),
        ExecuteProcess(cmd=gz_cmd, output='log', name='gazebo'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
             output='log', arguments=[
                 '/model/lite3/set_pose@geometry_msgs/msg/Pose]ignition.msgs.Pose',
                 '/lite3/gemini/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked',
                 '/lite3/mid360/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked',
                 '/lite3/front_cam@sensor_msgs/msg/Image[ignition.msgs.Image',
             ]),
        Node(package='lite3_gazebo_sim', executable='cloud_relay', output='screen'),
        # the camera's QR / scene recogniser (the sim renders none to read)
        Node(package='lite3_gazebo_sim', executable='objective_camera', output='screen',
             parameters=[{'scenario': scenario_path}]),
        Node(package='lite3_gazebo_sim', executable='gz_lite3', output='screen',
             parameters=[{'world': world, 'arena': json.dumps(sc.get('arena') or {}),
                          'start': [float(v) for v in sc['start']], **sim_params}]),
    ]
    if color_camera:
        # colour camera -> /camera/color/image_raw/compressed + camera_info (color_compress);
        # its own bridge, so the raw image is only bridged while color_compress subscribes
        actions += [
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_color_bridge',
                 output='log',
                 arguments=['/lite3/color/image@sensor_msgs/msg/Image[ignition.msgs.Image']),
            Node(package='lite3_gazebo_sim', executable='color_compress', output='screen'),
        ]
    if nav == 'nav2':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('lite3_navigation'), 'launch', 'navigation.launch.py')),
            launch_arguments={'odom_floor_z': '0.0', 'base_height': '0.30',
                              # the sim courses' cells (1.0 m); the real course is ~1.1 m
                              'grid_cell': str((sc.get('arena_info') or {}).get('cell', 1.1)),
                              'start_slam': 'true', 'start_nav2': 'true',
                              # the drone aim's one colour stream, pulled through the relay
                              # only while drone_launch asks (in the final cell)
                              'colour_topic': '/lite3/front_cam' if drone else '',
                              'log_level': lc('nav_log_level')}.items()))
    elif nav == 'ground_truth':
        actions.append(Node(package='lite3_crossing_sim', executable='fake_nav2', output='screen',
                            parameters=[{'world': world}]))
    else:
        actions.append(Node(package='lite3_gazebo_sim', executable='live_nav2', output='screen',
                            parameters=[{'dump_dir': lc('nav_dump_dir')}]))
    actions += [
        Node(package='lite3_obstacle_crossing', executable='obstacle_detector', output='screen',
             parameters=[{'config_file': obstacles, 'cloud_topics': clouds,
                          'snapshot_topic': lc('depth_snapshot').strip(),
                          **sc.get('detector_params', {})}]),
        Node(package='lite3_obstacle_crossing', executable='crossing_manager', output='screen',
             # CURTAIN_CHECK answers from the scenario's real curtains (no camera picture in
             # the sim), wrong 5 % of the time, 5 s each (docs/CURTAIN_FUNCTION.md)
             parameters=[{'config_file': obstacles, 'curtain_check': 'sim',
                          'curtain_truth': scenario_path, **sc.get('crossing_params', {})}]),
    ]
    if drone:
        # caven 2026-11-24: aim at the ball in the final cell after the mission (sim: no RPi)
        actions.append(Node(
            package='lite3_obstacle_crossing', executable='drone_launch', output='screen',
            # sim: Gazebo renders the camera slowly on CPU (a frame every 1-3 s); the LiDAR
            # is /livox/points (no LiDAR relay in the sim)
            parameters=[{'trigger': 'none', 'camera_hfov_deg': 70.0, 'floor_z': 0.0,
                         'camera_wait': 6.0, 'cloud_topic': '/livox/points',
                         'debug_dir': os.environ.get('LITE3_DRONE_DEBUG', ''),
                         'image_topic': '/lite3_nav/relay/colour/compressed', 'cmd_vel_topic': '/cmd_vel'}],
            on_exit=Shutdown()))
    if lc('rviz').lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                            arguments=['-d', os.path.join(share, 'rviz', 'lite3_sim.rviz')]))
    # LITE3_SCENE=agnes: Agnes's scene node on the colour camera, with the mock VLM + task report
    # servers on this host (scene.launch.py); the mission asks it to judge room photos
    scene_mission = {}
    if os.environ.get('LITE3_SCENE', '').lower() == 'agnes' and color_camera:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('lite3_obstacle_crossing'), 'launch',
                'scene.launch.py')),
            launch_arguments={'spotter': 'true', 'scene_node': 'agnes', 'mock_ai': 'true',
                              'mock_args': os.environ.get('LITE3_MOCK_ARGS', ''),
                              'scene_log_dir': os.environ.get('LITE3_SCENE_LOG_DIR', '')
                              }.items()))
        scene_mission = {'scene_reader': 'agnes', 'scene_image_topic': '/scene/frame'}
    if lc('mission').lower() == 'true':
        # give Gazebo a few seconds to load and start rendering before the dog starts looking
        # real Nav2 needs ~10 s more to configure and activate its lifecycle nodes
        delay = float(lc('mission_delay')) + (12.0 if nav == 'nav2' else 0.0)
        actions.append(TimerAction(period=delay, actions=[
            Node(package='lite3_obstacle_crossing', executable='mission_runner', output='screen',
                 parameters=[{'config_file': obstacles, 'mission_file': mission_file,
                              **scene_mission}],
                 # with the drone aim the run goes on after the mission (practice ends it)
                 on_exit=None if drone else Shutdown())]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value=''),
        DeclareLaunchArgument('drone', default_value=os.environ.get('LITE3_DRONE', 'true'),
                              description='drone_launch aims at the sim ball after the mission'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='also start RViz with rviz/lite3_sim.rviz'),
        DeclareLaunchArgument('nav', default_value='live'),
        DeclareLaunchArgument('mission', default_value='true'),
        DeclareLaunchArgument('mission_delay', default_value='8.0'),
        DeclareLaunchArgument('nav_dump_dir', default_value=''),
        DeclareLaunchArgument('detector_clouds', default_value=os.environ.get(
            # LITE3_DETECTOR_CLOUDS=/livox/points: LiDAR only, as the real dog runs (camera:=false)
            'LITE3_DETECTOR_CLOUDS', '/camera/depth/points,/livox/points')),
        DeclareLaunchArgument('depth_snapshot', default_value=os.environ.get(
            # LITE3_DEPTH_SNAPSHOT=/camera/depth/points with LITE3_DETECTOR_CLOUDS=/livox/points:
            # LiDAR all the time plus the depth cloud only during each cell stop
            'LITE3_DEPTH_SNAPSHOT', ''),
                              description="depth cloud read only at cell stops ('' = off)"),
        DeclareLaunchArgument('detector_cloud', default_value='',
                              description='one cloud only (old option); overrides detector_clouds'),
        DeclareLaunchArgument('nav_log_level', default_value='warn'),
        DeclareLaunchArgument('color_camera', default_value=os.environ.get(
            'LITE3_COLOR_CAMERA', 'true'),
                              description='640x480 colour camera on /camera/color/... (JPEG)'),
        OpaqueFunction(function=setup),
    ])
