"""Checks on nav2_params.yaml and the height shifting (no ROS needed)."""

import copy
import os

import pytest
import yaml

from lite3_navigation.params import scan_slice, set_cmd_vel_out, set_use_sim_time, shift_heights

PARAMS = os.path.join(os.path.dirname(__file__), '..', 'config', 'nav2_params.yaml')
SLAM = os.path.join(os.path.dirname(__file__), '..', 'config', 'slam_toolbox.yaml')


@pytest.fixture
def params():
    with open(PARAMS) as f:
        return yaml.safe_load(f)


def voxel(p, cm):
    return p[cm][cm]['ros__parameters']['voxel_layer']


def test_shift_moves_costmap_heights_by_floor_z(params):
    out = shift_heights(params, odom_floor_z=-0.30, base_height=0.30)
    for cm in ('local_costmap', 'global_costmap'):
        v0, v1 = voxel(params, cm), voxel(out, cm)
        assert v1['origin_z'] == pytest.approx(v0['origin_z'] - 0.30)
        assert v1['camera']['min_obstacle_height'] == pytest.approx(
            v0['camera']['min_obstacle_height'] - 0.30)
        assert v1['lidar']['max_obstacle_height'] == pytest.approx(
            v0['lidar']['max_obstacle_height'] - 0.30)
    # the input is not modified
    assert voxel(params, 'local_costmap')['origin_z'] == -0.30


def test_shift_moves_collision_monitor_into_base_link(params):
    out = shift_heights(params, odom_floor_z=0.0, base_height=0.30)
    cam = out['collision_monitor']['ros__parameters']['camera']
    assert cam['min_height'] == pytest.approx(0.13 - 0.30)
    assert cam['max_height'] == pytest.approx(0.80 - 0.30)


def test_voxel_grid_covers_every_marked_height(params):
    for cm in ('local_costmap', 'global_costmap'):
        v = voxel(params, cm)
        top = v['origin_z'] + v['z_resolution'] * v['z_voxels']
        for src in v['observation_sources'].split():
            assert v[src]['max_obstacle_height'] <= top + 1e-9
            # low enough to see the 15 cm step; low terrain under it is walked over (4x6b
            # block 1: unknown low cells left most Nav2 goals with no plan)
            assert v[src]['min_obstacle_height'] < 0.15


def test_both_sensors_feed_both_costmaps(params):
    for cm in ('local_costmap', 'global_costmap'):
        topics = {voxel(params, cm)[s]['topic'] for s in voxel(params, cm)['observation_sources'].split()}
        assert topics == {'/livox/points', '/camera/depth/points'}


def test_controller_is_mppi_omni_within_lite3_limits(params):
    fp = params['controller_server']['ros__parameters']['FollowPath']
    assert fp['plugin'] == 'nav2_mppi_controller::MPPIController'
    assert fp['motion_model'] == 'Omni'
    assert fp['model_dt'] == pytest.approx(
        1.0 / params['controller_server']['ros__parameters']['controller_frequency'])
    assert fp['vx_max'] <= 1.0 and fp['vy_max'] <= 0.5 and fp['wz_max'] <= 1.5
    vs = params['velocity_smoother']['ros__parameters']
    assert vs['max_velocity'] == [fp['vx_max'], fp['vy_max'], fp['wz_max']]


def test_cmd_vel_chain_ends_on_cmd_vel(params):
    cm = params['collision_monitor']['ros__parameters']
    assert cm['cmd_vel_in_topic'] == '/lite3_nav/cmd_vel_smoothed'
    assert cm['cmd_vel_out_topic'] == '/cmd_vel'


def test_cmd_vel_out_can_be_moved_to_a_mux_input(params):
    out = set_cmd_vel_out(copy.deepcopy(params), '/nav_vel')
    assert out['collision_monitor']['ros__parameters']['cmd_vel_out_topic'] == '/nav_vel'
    # internal topics never use the common names a lab twist_mux might listen on
    assert out['collision_monitor']['ros__parameters']['cmd_vel_in_topic'] not in (
        'cmd_vel_nav', '/cmd_vel_nav', 'cmd_vel_smoothed', '/cmd_vel_smoothed')


def test_unknown_space_is_plannable(params):
    g = params['global_costmap']['global_costmap']['ros__parameters']
    assert g['track_unknown_space'] is True
    assert params['planner_server']['ros__parameters']['GridBased']['allow_unknown'] is True


def test_use_sim_time_reaches_every_node(params):
    out = set_use_sim_time(params, True)
    assert out['local_costmap']['local_costmap']['ros__parameters']['use_sim_time'] is True
    assert out['bt_navigator']['ros__parameters']['use_sim_time'] is True


def test_scan_slice_is_above_the_floor_and_below_the_walls_top():
    # in base_flat (odom z = 0 plane): floor at odom_floor_z
    lo, hi = scan_slice(odom_floor_z=-0.30)          # robot: FAST-LIO starts base_link at z = 0
    assert lo == pytest.approx(0.0) and hi == pytest.approx(0.12)
    lo, hi = scan_slice(odom_floor_z=0.0)            # sim: odom z = 0 is the floor
    assert lo == pytest.approx(0.30) and hi == pytest.approx(0.42)


def test_slam_uses_our_frames():
    with open(SLAM) as f:
        p = yaml.safe_load(f)['slam_toolbox']['ros__parameters']
    # base_flat keeps map -> odom level (see flat_frame.py)
    assert (p['map_frame'], p['odom_frame'], p['base_frame']) == ('map', 'odom', 'base_flat')
    assert p['mode'] == 'mapping'
