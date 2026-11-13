"""The lab launch filter: keep the base layer, drop the lab's SLAM and Nav2.

The rule tests need nothing. The launch tests need the ROS 2 launch packages (skipped without
them) and walk a stand-in lab launch file shaped like a typical Nav2 + slam_toolbox bringup.
"""

import os
import textwrap

import pytest

from lite3_navigation.lab_filter import Rules, parse_args


def test_rules_drop_nav2_and_slam_but_keep_the_base_layer():
    r = Rules()
    for pkg in ('nav2_controller', 'nav2_bt_navigator', 'nav2_lifecycle_manager', 'slam_toolbox',
                'pointcloud_to_laserscan', 'nav2_amcl', 'nav2_map_server'):
        assert r.drop_node(pkg), pkg
    for pkg in ('twist_mux', 'fast_lio', 'livox_ros_driver2', 'robot_state_publisher',
                'domain_bridge', 'orbbec_camera', 'transfer', 'rviz2'):
        assert not r.drop_node(pkg), pkg
    assert r.drop_include('/opt/ros/humble/share/nav2_bringup/launch/navigation_launch.py')
    assert r.drop_include('/opt/ros/humble/share/slam_toolbox/launch/online_async_launch.py')
    assert not r.drop_include('/home/user/ros2_ws/install/fast_lio/share/fast_lio/launch/mapping.launch.py')
    assert r.drop_command('ros2 launch nav2_bringup navigation_launch.py')


def test_lab_nav2_component_container_node_is_dropped():
    # unit 07's lite3_navigation.launch.py: Node(rclcpp_components/component_container_isolated,
    # name=nav2_container), which survived the package rules (2026-11-13)
    r = Rules()
    assert r.drop_node('rclcpp_components', 'component_container_isolated', 'nav2_container')
    assert not r.drop_node('rclcpp_components', 'component_container', 'camera_container')


def test_extra_drop_and_keep_patterns():
    r = Rules(extra_drop=Rules.split('lab_slam, .*octomap.*'), keep=Rules.split('nav2_map_server'))
    assert r.drop_node('lab_slam')
    assert r.drop_node('some_pkg', 'octomap_server_node')
    assert not r.drop_node('nav2_map_server')
    assert r.drop_node('nav2_planner')


def test_parse_args():
    assert parse_args('slam:=True  map:=/x/y.yaml') == [('slam', 'True'), ('map', '/x/y.yaml')]
    assert parse_args('') == []
    with pytest.raises(ValueError):
        parse_args('slam=True')


LAB = '''
import os
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

HERE = os.path.dirname(__file__)


def late(context):
    return [Node(package='nav2_planner', executable='planner_server', name='planner_server')]


def generate_launch_description():
    slam = LaunchConfiguration('slam')
    return LaunchDescription([
        DeclareLaunchArgument('slam', default_value='False'),
        DeclareLaunchArgument('mux_pkg', default_value='twist_mux'),
        Node(package='fast_lio', executable='fastlio_mapping', name='laserMapping'),
        Node(package=LaunchConfiguration('mux_pkg'), executable='twist_mux', name='twist_mux'),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             condition=IfCondition(slam)),
        Node(package='nav2_amcl', executable='amcl', name='amcl', condition=UnlessCondition(slam)),
        Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(HERE, 'nav2_bringup', 'navigation_launch.py'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(HERE, 'sub.launch.py'))),
        GroupAction([Node(package='nav2_controller', executable='controller_server'),
                     Node(package='robot_state_publisher', executable='robot_state_publisher')]),
        TimerAction(period=0.2, actions=[
            Node(package='nav2_bt_navigator', executable='bt_navigator'),
            Node(package='demo_nodes_py', executable='talker', name='timer_talker')]),
        OpaqueFunction(function=late),
        ComposableNodeContainer(
            name='nav2_container', namespace='', package='rclcpp_components',
            executable='component_container_isolated',
            composable_node_descriptions=[
                ComposableNode(package='nav2_controller', plugin='nav2_controller::ControllerServer')]),
    ])
'''

SUB = '''
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='livox_ros_driver2', executable='livox_ros_driver2_node', name='livox'),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother'),
    ])
'''

NAV2 = '''
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([Node(package='nav2_bt_navigator', executable='bt_navigator')])
'''


@pytest.fixture
def lab_dir(tmp_path):
    (tmp_path / 'lab.launch.py').write_text(textwrap.dedent(LAB))
    (tmp_path / 'sub.launch.py').write_text(textwrap.dedent(SUB))
    (tmp_path / 'nav2_bringup').mkdir()
    (tmp_path / 'nav2_bringup' / 'navigation_launch.py').write_text(textwrap.dedent(NAV2))
    return tmp_path


def test_dry_run_report_keeps_base_layer_and_drops_nav2_slam(lab_dir, capsys):
    pytest.importorskip('launch_ros')
    from lite3_navigation import lab_launch_report
    code = lab_launch_report.main(['--launch', str(lab_dir / 'lab.launch.py'), '--args', 'slam:=True'])
    out = capsys.readouterr().out
    print(out)
    keep = [l for l in out.splitlines() if l.strip().startswith('keep')]
    drop = [l for l in out.splitlines() if l.strip().startswith('DROP')]
    kept = ' '.join(keep)
    for name in ('fast_lio', 'twist_mux', 'livox_ros_driver2', 'robot_state_publisher',
                 'timer_talker'):
        assert name in kept, name
    dropped = ' '.join(drop)
    for name in ('slam_toolbox', 'pointcloud_to_laserscan', 'nav2_bringup', 'nav2_controller',
                 'nav2_velocity_smoother', 'nav2_planner', 'nav2_bt_navigator', 'nav2_container'):
        assert name in dropped, name
    assert 'amcl' not in out           # condition false with slam:=True: never started anyway
    assert code == 0


def test_live_launch_starts_only_the_base_layer(lab_dir, tmp_path):
    """Run the filtered lab launch for real with stand-in executables; record what was started."""
    pytest.importorskip('launch_ros')
    import launch
    from launch_ros.actions import Node
    from lite3_navigation.lab_filter import Rules, lab_include

    started = []
    orig = Node.execute

    def fake_execute(self, context):         # record instead of spawning a process
        started.append(self.node_package if isinstance(self.node_package, str) else
                       launch.utilities.perform_substitutions(
                           context, launch.utilities.normalize_to_list_of_substitutions(self.node_package)))
        return None

    Node.execute = fake_execute
    try:
        logs = []
        ld = launch.LaunchDescription([
            lab_include(str(lab_dir / 'lab.launch.py'), [('slam', 'True')], Rules(), logs.append),
            launch.actions.TimerAction(period=1.0, actions=[launch.actions.Shutdown()]),
        ])
        ls = launch.LaunchService(noninteractive=True)
        ls.include_launch_description(ld)
        assert ls.run() == 0
    finally:
        Node.execute = orig
    # containers are Nodes too: nav2_container's package rclcpp_components must not start
    assert sorted(started) == sorted(['fast_lio', 'twist_mux', 'livox_ros_driver2',
                                      'robot_state_publisher', 'demo_nodes_py']), (started, logs)
    assert any('DROP' in l and 'slam_toolbox' in l for l in logs)
