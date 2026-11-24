"""Bring up the detector and crossing manager (and optionally a mission).

  ros2 launch lite3_obstacle_crossing obstacle_crossing.launch.py
  ros2 launch lite3_obstacle_crossing obstacle_crossing.launch.py mission:=/path/to/mission.yaml
  ros2 launch lite3_obstacle_crossing obstacle_crossing.launch.py dry_run:=true
  ros2 launch lite3_obstacle_crossing obstacle_crossing.launch.py stairs_ai:=false  # stairs WITHOUT the AI gait
  ros2 launch lite3_obstacle_crossing obstacle_crossing.launch.py cmd_vel_topic:=/some_mux_input

Start the base layer and Nav2 first (lite3_navigation robot.launch.py starts both, and this file
too with crossing:=true). cmd_vel_topic overrides robot_params.yaml for the crossing manager and
the mission's search spin.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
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
    sim = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}

    def detector_node(context):
        clouds = [t.strip() for t in
                  LaunchConfiguration('cloud_topics').perform(context).split(',') if t.strip()]
        over = {'cloud_topics': clouds} if clouds else {}
        snap = LaunchConfiguration('snapshot_topic').perform(context).strip()
        if snap:
            over['snapshot_topic'] = snap
        return [Node(package='lite3_obstacle_crossing', executable='obstacle_detector',
                     output='screen', parameters=[params, common, sim, over])]

    def driving_nodes(context):
        topic = LaunchConfiguration('cmd_vel_topic').perform(context).strip()
        cmd = {'cmd_vel_topic': topic} if topic else {}    # '' keeps robot_params.yaml's
        # scene reading on the dog (docs/SCENE_ON_DOG.md); '' keeps the node's own default
        sc = {k: LaunchConfiguration(k).perform(context).strip()
              for k in ('scene_reader', 'scene_image_topic', 'vlm_url', 'report_url')}
        sc = {k: v for k, v in sc.items() if v}
        vlm = {k: v for k, v in sc.items() if k == 'vlm_url'}
        if sc.get('scene_reader') == 'agnes' and sc.get('scene_image_topic'):
            # the scene node is the one camera subscriber: the curtain check reads its copy too
            vlm['curtain_image_topic'] = sc['scene_image_topic']
        return [
            Node(package='lite3_obstacle_crossing', executable='crossing_manager', output='screen',
                 parameters=[params, common, cmd, sim, vlm,
                             {'dry_run': ParameterValue(LaunchConfiguration('dry_run'), value_type=bool),
                              'stairs_ai': ParameterValue(LaunchConfiguration('stairs_ai'),
                                                          value_type=bool)}]),
            Node(package='lite3_obstacle_crossing', executable='mission_runner', output='screen',
                 condition=IfCondition(PythonExpression(["'", mission, "' != ''"])),
                 parameters=[params, common, cmd, sim, sc, {'mission_file': mission}]),
        ]

    return LaunchDescription([
        DeclareLaunchArgument('obstacles', default_value=os.path.join(share, 'config', 'obstacles.yaml')),
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'robot_params.yaml')),
        DeclareLaunchArgument('mission', default_value=''),
        DeclareLaunchArgument('dry_run', default_value='false'),
        DeclareLaunchArgument('stairs_ai', default_value='true',
                              description='STAIRS in the AI gait (real dog default, caven '
                                          '2026-11-20); false = REG/RUG gaits on the stairs'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='',
                              description="topic that drives the dog ('' = robot_params.yaml)"),
        DeclareLaunchArgument('scene_reader', default_value='',
                              description="SCENE reader: 'dog' (QR + VLM) or 'none' (sim)"),
        DeclareLaunchArgument('scene_image_topic', default_value=''),
        DeclareLaunchArgument('vlm_url', default_value='',
                              description="VLM query URL ('' = the node's default)"),
        DeclareLaunchArgument('report_url', default_value='',
                              description="task report URL ('' = the node's default)"),
        DeclareLaunchArgument('cloud_topics', default_value='',
                              description="comma list overriding the detector's cloud_topics "
                                          "('' = robot_params.yaml)"),
        DeclareLaunchArgument('snapshot_topic', default_value='',
                              description="depth cloud read only at cell stops ('' = off)"),
        OpaqueFunction(function=detector_node),
        OpaqueFunction(function=driving_nodes),
    ])
