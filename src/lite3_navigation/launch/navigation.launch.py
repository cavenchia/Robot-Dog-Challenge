"""SLAM + Nav2 for the Lite3, from scratch at the start of the run (no pre-built map).

  ros2 launch lite3_navigation navigation.launch.py                       # on the group VC
  ros2 launch lite3_navigation navigation.launch.py odom_floor_z:=-0.30   # if odom z=0 is the body
  ros2 launch lite3_navigation navigation.launch.py start_slam:=false     # Nav2 only (map from elsewhere)

Starts:
  flat_base                TF base_link -> base_flat: base_link levelled onto odom's z = 0 plane
  pointcloud_to_laserscan  /livox/points -> /scan in base_flat, a level slice 0.3-0.9 m above the
                           floor (walls, props)
  terrain_gate             /livox/points, /camera/depth/points without the confirmed low terrain
                           cells -> /lite3_nav/gated/*, what the costmaps and collision monitor read
  slam_toolbox             online async mapping on base_flat: /map + a level TF map -> odom
  Nav2                     planner (Smac 2D), controller (MPPI omni), behaviors,
                           bt_navigator (navigate_to_pose, used by crossing_manager and
                           mission_runner), velocity_smoother, collision_monitor

Run this instead of the course's lite3_launcher Nav2, not next to it (two map -> odom publishers
and two Nav2 stacks fight). The robot drivers (odom -> base_link TF, /leg_odom2, the clouds) must
already be up. On the robot, robot.launch.py does both: the lab base layer without its SLAM/Nav2,
then this file.

cmd_vel: controller/behaviors -> /lite3_nav/cmd_vel_raw -> velocity_smoother ->
/lite3_nav/cmd_vel_smoothed -> collision_monitor -> cmd_vel_out (/cmd_vel). The internal topics have
their own names so a lab twist_mux listening on /cmd_vel_nav can't pick up an unchecked command.
collision_monitor:=false skips it (the smoother then publishes cmd_vel_out itself): a field
fallback if the monitor stops the dog for no reason.

body_crop (body_crop:=true): the collision monitor's LiDAR source without the dog's own body
(/lite3_nav/cm/livox). On the real dog, returns off its own head/legs sat inside the footprint and
the monitor zeroed every command (2026-11-13).
"""

import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from lite3_navigation.params import rewrite, scan_slice

CM_LIDAR = '/lite3_nav/cm/livox'

GATED = '/lite3_nav/gated/'
RELAY = '/lite3_nav/relay/'
LIVOX_RAW = RELAY + 'livox_lidar'     # the relayed Livox CustomMsg (lidar_once:=true)
RAW_CMD = '/lite3_nav/cmd_vel_raw'
SMOOTH_CMD = '/lite3_nav/cmd_vel_smoothed'
# no smoother_server or waypoint_follower (caven 2026-11-22): the mission only sends
# navigate_to_pose and navigate_no_spin.xml never smooths a path, so both sat idle
NAV2_NODES = ['controller_server', 'planner_server', 'behavior_server',
              'bt_navigator', 'velocity_smoother', 'collision_monitor']


def setup(context):
    share = get_package_share_directory('lite3_navigation')
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    sim = lc('use_sim_time').lower() == 'true'
    floor_z = float(lc('odom_floor_z'))
    base_h = float(lc('base_height'))
    params_in = lc('params_file') or os.path.join(share, 'config', 'nav2_params.yaml')
    params = os.path.join(tempfile.mkdtemp(prefix='lite3_nav_'), 'nav2_params.yaml')
    slam_params = lc('slam_params_file') or os.path.join(share, 'config', 'slam_toolbox.yaml')
    log = lc('log_level')
    gate = lc('terrain_gate').lower() == 'true'
    lidar_src, cam = lc('lidar_topic'), lc('camera_topic')
    use_cam = lc('camera').lower() == 'true'
    # cloud_relay (2026-11-20): every VC process subscribing to a NUC topic pulls its own copy
    # over the NUC link; with relay:=true only the relay does, and our nodes read its output.
    relay = lc('relay').lower() == 'true'
    lidar_feed = RELAY + 'livox' if relay else lidar_src
    cam_feed = RELAY + 'camera' if relay else cam
    gated = {lidar_feed: GATED + 'livox', cam_feed: GATED + 'camera'} if gate else None
    # nav2_params.yaml names the NUC topics; point them at what our nodes really read
    topic_map = ({lidar_src: GATED + 'livox', cam: GATED + 'camera'} if gate else
                 {lidar_src: lidar_feed, cam: cam_feed} if relay else None)
    use_cm = lc('collision_monitor').lower() == 'true'
    crop = use_cm and lc('body_crop').lower() == 'true'
    lidar_in = gated[lidar_feed] if gated else lidar_feed
    rewrite(params_in, params, floor_z, base_h, sim, lc('cmd_vel_out'), topic_map,
            {lidar_in: CM_LIDAR} if crop else None)
    min_obs = os.environ.get('LITE3_COSTMAP_MIN_OBS', '').strip()
    if min_obs:
        # A/B switch (24 Nov): the voxel sources' lowest obstacle height, 0.13 m in the yaml.
        # The troughs became 10 cm ribs: under 0.13 Nav2 plans straight over them (A
        # real_704r10 walked onto them as floor at 10 s and froze at tilt 21 to the end)
        with open(params) as f:
            pr = yaml.safe_load(f)
        for node, sub in (('local_costmap', 'local_costmap'), ('global_costmap', 'global_costmap')):
            layer = pr[node][sub]['ros__parameters'].get('voxel_layer', {})
            for src in str(layer.get('observation_sources', '')).split():
                o_ = layer.get(src, {})
                if 'min_obstacle_height' in o_:
                    # (the yaml's 0.13 above the floor, already shifted into the odom frame)
                    o_['min_obstacle_height'] = float(o_['min_obstacle_height']) - 0.13 + \
                        float(min_obs)
        with open(params, 'w') as f:
            yaml.safe_dump(pr, f, sort_keys=False)
    if not use_cam:
        # 2026-11-20: no depth-camera subscribers (costmaps, collision monitor). Test whether the
        # depth cloud copies from the NUC starve FAST-LIO's IMU on the shared link.
        with open(params) as f:
            pr = yaml.safe_load(f)
        for node, sub in (('local_costmap', 'local_costmap'), ('global_costmap', 'global_costmap')):
            layer = pr[node][sub]['ros__parameters']['voxel_layer']
            layer['observation_sources'] = ' '.join(
                s for s in str(layer['observation_sources']).split() if s != 'camera')
        cm = pr['collision_monitor']['ros__parameters']
        cm['observation_sources'] = [s for s in cm['observation_sources'] if s != 'camera']
        with open(params, 'w') as f:
            yaml.safe_dump(pr, f, sort_keys=False)
    nav2_nodes = [n for n in NAV2_NODES if use_cm or n != 'collision_monitor']
    zmin, zmax = scan_slice(floor_z)
    common = {'use_sim_time': sim}
    remap_cmd = [('cmd_vel', RAW_CMD)]

    actions = []
    relay_started = relay and (lc('start_slam').lower() == 'true' or
                               lc('start_nav2').lower() == 'true')
    if relay and (lc('start_slam').lower() == 'true' or lc('start_nav2').lower() == 'true'):
        ins, outs = [lidar_src], [lidar_feed]
        strides, ranges, rates = [1], [0.0], [0.0]          # LiDAR: pass-through, one copy
        demand = [False]
        kinds = ['cloud']
        raws, frames = [''], [0]
        if lc('lidar_once').lower() == 'true':
            # real dog 2026-11-24: pull only the Livox CustomMsg (what FAST-LIO reads), pass its
            # bytes on for FAST-LIO (robot.launch.py remaps it) and decode it for our nodes:
            # the LiDAR crosses the NUC link once instead of twice
            ins[0], kinds[0], raws[0] = lc('livox_custom_topic'), 'livox_custom', LIVOX_RAW
        # depth_snapshot:=true without camera:=true: the relay pulls the depth cloud only at the
        # mission's cell stops (/lite3_nav/depth_snapshot), for the detector alone
        snap = not use_cam and lc('depth_snapshot').lower() == 'true'
        if use_cam or snap:
            # depth_source:=image (snapshot mode only): pull the 0.6 MB depth image instead of
            # the 3.8 MB cloud and project it on the VC (the fallback if the cloud still
            # overloads the NUC link)
            img = snap and lc('depth_source').lower() == 'image'
            ins.append(lc('depth_image_topic') if img else cam)
            kinds.append('depth_image' if img else 'cloud')
            outs.append(cam_feed)
            strides.append(int(lc('camera_stride')))
            ranges.append(float(lc('camera_max_range')))
            rates.append(float(lc('camera_rate')))
            demand.append(snap)
            raws.append('')
            # snapshot pulls end after this many frames (real dog 2026-11-24: a 2 s image pull
            # left /imu/data with gaps up to 0.76 s); 0 = the whole pull time
            frames.append(int(lc('snapshot_frames')) if snap else 0)
        trigs = [''] * len(ins)
        if lc('colour_topic'):
            # drone aim (caven 2026-11-24): ONE colour stream, pulled only while drone_launch
            # asks for it on its own trigger (in the final cell), shrunk and rate-limited
            ins.append(lc('colour_topic'))
            outs.append(RELAY + 'colour/compressed')
            kinds.append('colour')
            strides.append(int(lc('colour_stride')))
            ranges.append(0.0)
            rates.append(float(lc('colour_rate')))
            demand.append(True)
            raws.append('')
            frames.append(0)
            trigs.append('/lite3_nav/colour_request')
        actions.append(Node(
            package='lite3_navigation', executable='cloud_relay', name='cloud_relay',
            output='screen', parameters=[{**common, 'inputs': ins, 'outputs': outs,
                                          'strides': strides, 'max_ranges': ranges,
                                          'max_rates': rates, 'on_demand': demand,
                                          'kinds': kinds, 'raw_outputs': raws,
                                          'max_frames': frames, 'triggers': trigs}]))
    if lc('colour_topic') and not relay_started:
        # no LiDAR relay (relay:=false, the sim): a relay of its own for the colour stream
        actions.append(Node(
            package='lite3_navigation', executable='cloud_relay', name='colour_relay',
            output='screen', parameters=[{**common, 'inputs': [lc('colour_topic')],
                                          'outputs': [RELAY + 'colour/compressed'], 'kinds': ['colour'],
                                          'strides': [int(lc('colour_stride'))],
                                          'max_ranges': [0.0],
                                          'max_rates': [float(lc('colour_rate'))],
                                          'on_demand': [True], 'max_frames': [0],
                                          'raw_outputs': [''],
                                          'triggers': ['/lite3_nav/colour_request'],
                                          'warmup_s': 0.0}]))
    if lc('start_slam').lower() == 'true':
        actions += [
            Node(package='lite3_navigation', executable='flat_base', name='flat_base',
                 output='screen', parameters=[common]),
            Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
                 name='lidar_to_scan', output='screen',
                 remappings=[('cloud_in', lidar_feed), ('scan', '/scan')],
                 parameters=[{**common, 'target_frame': 'base_flat', 'transform_tolerance': 0.05,
                              # each cloud waits here until FAST-LIO's odom for its stamp is on
                              # /tf (~0.5 s). The default queue (a few clouds) overflowed at the
                              # relay's full 10 Hz and dropped EVERY scan, so SLAM froze (real
                              # dog 2026-11-20); before the relay the LiDAR arrived at 1-3 Hz.
                              'queue_size': 50,
                              'min_height': zmin, 'max_height': zmax,
                              'angle_min': -3.14159, 'angle_max': 3.14159,
                              'angle_increment': 0.00873,       # 0.5 deg
                              'scan_time': 0.1, 'range_min': 0.45, 'range_max': 15.0,
                              'use_inf': True, 'inf_epsilon': 1.0}]),
            # map -> odom jumps (delocalisation) on /localization/jump: the mission stops
            Node(package='lite3_navigation', executable='loc_guard', name='loc_guard',
                 output='screen', parameters=[common]),
            # SLAM's scans pass a gate the crossings close (slam_toolbox's own pause didn't
            # hold map -> odom still, scan_gate.py)
            Node(package='lite3_navigation', executable='scan_gate', name='scan_gate',
                 output='screen', parameters=[common],
                 remappings=[('scan_in', '/scan'), ('scan_out', '/scan_slam')]),
            Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
                 output='screen', parameters=[slam_params, common, {'scan_topic': '/scan_slam'}],
                 arguments=['--ros-args', '--log-level', log]),
        ]
    if lc('start_nav2').lower() == 'true':
        args = ['--ros-args', '--log-level', log]
        if gate:
            # confirmed low terrain cells out of the costmap clouds, so Nav2 plans and walks
            # through them (lite3_obstacle_crossing/terrain_gate.py)
            actions.append(Node(
                package='lite3_obstacle_crossing', executable='terrain_gate', name='terrain_gate',
                output='screen', parameters=[{**common, 'floor_z': floor_z,
                                              'grid_cell': float(lc('grid_cell')),
                                              'inputs': list(gated.keys()),
                                              'outputs': list(gated.values())}],
                remappings=[('speed_limit', '/speed_limit')]))
        actions += [
            Node(package='nav2_controller', executable='controller_server', respawn=True, respawn_delay=2.0, output='screen',
                 parameters=[params], remappings=remap_cmd, arguments=args),
            Node(package='nav2_planner', executable='planner_server', respawn=True, respawn_delay=2.0, name='planner_server',
                 output='screen', parameters=[params], arguments=args),
            Node(package='nav2_behaviors', executable='behavior_server', respawn=True, respawn_delay=2.0, name='behavior_server',
                 output='screen', parameters=[params], remappings=remap_cmd, arguments=args),
            # no Spin recovery, no global costmap wipe (behavior_trees/navigate_no_spin.xml)
            Node(package='nav2_bt_navigator', executable='bt_navigator', respawn=True, respawn_delay=2.0, name='bt_navigator',
                 output='screen', parameters=[params, {'default_nav_to_pose_bt_xml': os.path.join(
                     share, 'behavior_trees', 'navigate_no_spin.xml')}], arguments=args),
            Node(package='nav2_velocity_smoother', executable='velocity_smoother', respawn=True, respawn_delay=2.0,
                 name='velocity_smoother', output='screen', parameters=[params], arguments=args,
                 remappings=[('cmd_vel', RAW_CMD), ('cmd_vel_smoothed',
                                                     SMOOTH_CMD if use_cm else lc('cmd_vel_out'))]),
        ]
        if use_cm:
            actions.append(Node(
                package='nav2_collision_monitor', executable='collision_monitor', respawn=True,
                respawn_delay=2.0, name='collision_monitor', output='screen', parameters=[params],
                arguments=args))
        if crop:
            actions.append(Node(
                package='lite3_navigation', executable='body_crop', name='body_crop',
                output='screen', parameters=[{**common, 'input': lidar_in, 'output': CM_LIDAR}]))
        actions += [
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_navigation', output='screen',
                 # a server that dies (planner_server segfaulted on "Robot is out of bounds of
                 # the costmap" 2 s into the run and Nav2 stayed down all run, 4x6b_boards
                 # rounds 158-160 seed 512) is respawned above and brought back up here
                 parameters=[{**common, 'autostart': True, 'node_names': nav2_nodes,
                              'bond_timeout': 10.0, 'attempt_respawn_reconnection': True,
                              'bond_respawn_max_duration': 30.0}]),
        ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('start_slam', default_value='true'),
        DeclareLaunchArgument('start_nav2', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=''),
        DeclareLaunchArgument('slam_params_file', default_value=''),
        DeclareLaunchArgument('lidar_topic', default_value='/livox/points'),
        DeclareLaunchArgument('camera_topic', default_value='/camera/depth/points'),
        # Nav2 plans and walks through confirmed low terrain cells (terrain_gate)
        DeclareLaunchArgument('terrain_gate', default_value='true'),
        # course cell size: terrain_gate opens whole cells (0 = only what the detector saw)
        DeclareLaunchArgument('grid_cell', default_value='1.02'),   # booklet v5 cell pitch
        # z of the floor in the odom frame. 0.0 if odom -> base_link z is the body height (sim);
        # -base_height if the robot's odom keeps base_link at z = 0.
        DeclareLaunchArgument('odom_floor_z', default_value='0.0'),
        DeclareLaunchArgument('base_height', default_value='0.30'),
        DeclareLaunchArgument('cmd_vel_out', default_value='/cmd_vel',
                              description='where Nav2 (collision_monitor) sends the final command'),
        DeclareLaunchArgument('collision_monitor', default_value='true',
                              description='false: no collision monitor, the smoother drives cmd_vel_out'),
        DeclareLaunchArgument('body_crop', default_value='true',
                              description="collision monitor LiDAR without the dog's own body"),
        # Defaults keep the Gazebo sim as it was (camera in the costmaps, no relay). The real dog
        # goes through robot.launch.py, which defaults to camera:=false relay:=true and passes both.
        DeclareLaunchArgument('camera', default_value='true',
                              description='false: costmaps and collision monitor use the LiDAR only '
                                          '(the depth cloud is 440 Mbit/s from the NUC per copy)'),
        DeclareLaunchArgument('depth_snapshot', default_value='false',
                              description='with relay:=true camera:=false: depth cloud only at '
                                          'the cell stops (the detector\'s snapshot mode)'),
        DeclareLaunchArgument('depth_source', default_value='points',
                              description='depth_snapshot source: points (/camera/depth/points) '
                                          'or image (depth_image_topic, projected on the VC)'),
        DeclareLaunchArgument('depth_image_topic', default_value='/camera/depth/image_raw'),
        DeclareLaunchArgument('colour_topic', default_value='',
                              description="colour camera the relay pulls ONLY while the drone "
                                          "aim asks (/lite3_nav/colour_request); '' = none"),
        DeclareLaunchArgument('colour_stride', default_value='1',
                              description='2 = half width and height before JPEG'),
        DeclareLaunchArgument('colour_rate', default_value='5.0'),
        DeclareLaunchArgument('lidar_once', default_value='false',
                              description='with relay:=true: pull only the Livox CustomMsg '
                                          '(livox_custom_topic), relay it for FAST-LIO and decode '
                                          'it for our nodes, instead of also pulling lidar_topic'),
        DeclareLaunchArgument('livox_custom_topic', default_value='/livox/lidar'),
        DeclareLaunchArgument('snapshot_frames', default_value='2',
                              description='depth_snapshot: unsubscribe after this many frames '
                                          '(0 = keep pulling for the whole stop)'),
        DeclareLaunchArgument('relay', default_value='false',
                              description='true: pull each NUC cloud once (cloud_relay) and share it'),
        DeclareLaunchArgument('camera_stride', default_value='4',
                              description='relay keeps every n-th depth row and column'),
        DeclareLaunchArgument('camera_max_range', default_value='3.0'),
        DeclareLaunchArgument('camera_rate', default_value='5.0',
                              description='Hz of the relayed depth cloud'),
        DeclareLaunchArgument('log_level', default_value='info'),
        OpaqueFunction(function=setup),
    ])
