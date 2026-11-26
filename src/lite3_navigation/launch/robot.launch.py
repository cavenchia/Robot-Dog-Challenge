"""The whole robot stack on the group computer: the lab's base layer, our SLAM + Nav2, our crossing.

  ros2 launch lite3_navigation robot.launch.py                       # lab base layer + our SLAM/Nav2
  ros2 launch lite3_navigation robot.launch.py crossing:=true dry_run:=true
  ros2 launch lite3_navigation robot.launch.py crossing:=true mission:=$HOME/ros2_ws/missions/m.yaml
  ros2 launch lite3_navigation robot.launch.py lab_launch:=none      # base layer already running
  ros2 launch lite3_navigation robot.launch.py crossing:=true mission:=... scene:=true mock_ai:=true
  ros2 launch lite3_navigation robot.launch.py crossing:=true mission:=... drone:=true drone_url:=http://<rpi>:8080/launch

Replaces `ros2 launch lite3_launcher lite3.launch.py slam:=True` (do not run both). It runs that
same lab launch file with the same arguments (lab_args), minus everything that belongs to the lab's
SLAM and Nav2 (see lite3_navigation/lab_filter.py), and adds ours after nav_delay seconds:

  lab base layer   drivers, FAST-LIO odom -> base_link, twist_mux, bridges ... (whatever else the
                   lab file starts; each node is logged as "lab: keep" or "lab: DROP")
  flat_base        base_link -> base_flat (level, on odom z = 0) so our map frame doesn't tilt
  our SLAM         pointcloud_to_laserscan + slam_toolbox (map -> odom)
  our Nav2         planner, MPPI, smoother, collision monitor -> cmd_vel_topic
  crossing         (crossing:=true) obstacle detector + crossing manager (+ mission_runner)

Test procedure and arguments: docs/ROBOT_BRINGUP.md. Check the keep/drop list before the first
run with
  ros2 run lite3_navigation lab_launch_report
and adjust with lab_drop:=<regex,...> / lab_keep:=<regex,...>.

cmd_vel_out: where Nav2's last stage and the crossing code publish. Default /nav_cmd_vel, the lab
twist_mux's navigation input on unit 07 (2026-11-13), so the joystick (priority 100) always wins
and twist_mux is the only /cmd_vel publisher. Our Nav2's internal topics live under /lite3_nav/ so a mux input
named /cmd_vel_nav or /cmd_vel_smoothed never picks up an unsmoothed, unchecked command.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
                            TimerAction)
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from lite3_navigation.lab_filter import Rules, lab_include, parse_args, resolve_launch_file


def setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    actions = []
    if lc('dds_eth0').lower() not in ('', 'false', 'off', '0'):
        # real dog 26 Nov: announce/listen on one address only, so the lab bridge (System
        # Computer, domain 67 -> 14) stops sending every topic twice, once per address (camera-
        # copy ramp: IMU 165 -> 25 Hz before, 200 Hz up to 1 Gbit/s after). Includes the large
        # buffers, so it replaces dds_profile.
        from lite3_navigation.dds_eth0 import write_profile
        spec = 'auto' if lc('dds_eth0').lower() in ('true', 'on', '1', 'auto') else lc('dds_eth0')
        xml, iface, addr = write_profile(spec)
        actions += [SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', xml),
                    LogInfo(msg=f'Fast DDS on {iface} {addr} only (+ loopback, shm), 4 MB buffers: '
                                f'{xml}')]
    elif lc('dds_profile').lower() == 'true':
        # before anything starts, so the lab nodes (FAST-LIO) get the big buffers too
        xml = os.path.join(get_package_share_directory('lite3_navigation'), 'config',
                           'fastdds_large_buffers.xml')
        actions += [SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', xml),
                    LogInfo(msg=f'Fast DDS profile {xml} (4 MB socket buffers, 8 MB shm)')]
    arena = lc('arena').strip().upper()
    if arena:
        # caven 26 Nov: the scoring server files reports under the arena of the group's slot (set
        # on the marshal page, not by us). scene_agnes checks each reply's "course" against this
        # and warns loudly on a mismatch, so a slot started on the wrong arena shows at once.
        actions += [SetEnvironmentVariable('SCENE_ARENA', arena)]
        # the scoring server has one report route per practice course (/task_report_A,
        # /task_report_B; plain /task_report files under the group's marshal-page course)
        if arena in ('A', 'B') and not os.environ.get('SCENE_REPORT_URL'):
            url = f'http://192.168.10.141:8001/task_report_{arena}'
            actions += [SetEnvironmentVariable('SCENE_REPORT_URL', url),
                        LogInfo(msg=f'arena {arena}: scene reports go to {url}')]
        actions += [LogInfo(msg=f'arena {arena}: each reply\'s course is checked against {arena}')]
    if not os.environ.get('LITE3_TERRAIN_NOISE_X'):
        # the real dog: one terrain vote in 8+ unknown is no type (caven's arena B run 26 Nov:
        # the start cell's own front edge, {unknown 17, terrain_cell 1}, crossed as a tile;
        # full2/full5 the same). The sims keep 30 (sim A/B 4/6 vs 2/6)
        actions += [SetEnvironmentVariable('LITE3_TERRAIN_NOISE_X', '8'),
                    LogInfo(msg='real dog: LITE3_TERRAIN_NOISE_X 8')]
    if not os.environ.get('LITE3_TALL_STAIRS_H'):
        # the real dog: the stairs read h 0.65-0.66, step 0.11-0.15, w 0.89-0.92 in 4 runs on 26
        # Nov (stairs4: unknown 1 h 0.65 left as a wall). 0.55 m+ with a stairs step and face is
        # the stairs; STAIRS_CHECK / DEPTH_STAIRS confirm at the line-up. The sims keep 0.70
        actions += [SetEnvironmentVariable('LITE3_TALL_STAIRS_H', '0.55'),
                    LogInfo(msg='real dog: LITE3_TALL_STAIRS_H 0.55')]
    if not os.environ.get('LITE3_TALL_STAIRS_STEP_MIN'):
        # the real stairs' first step reads 0.08 m+ (sims 0.12 against phantom retypes)
        actions += [SetEnvironmentVariable('LITE3_TALL_STAIRS_STEP_MIN', '0.08'),
                    LogInfo(msg='real dog: LITE3_TALL_STAIRS_STEP_MIN 0.08')]
    if not os.environ.get('LITE3_STAIRS_MAX_H'):
        # the real stairs' handrails may read tall: only a 1.20 m+ stairs track is a wall
        actions += [SetEnvironmentVariable('LITE3_STAIRS_MAX_H', '1.20'),
                    LogInfo(msg='real dog: LITE3_STAIRS_MAX_H 1.20')]
    if not os.environ.get('LITE3_MUSTDO_FIRST'):
        # no sim-made refusal vetoes the curtain or the stairs on the real dog (tile-first,
        # 0-room pre-stage, the 5-min stalled-walk cap), and 4 tries before giving up on one
        actions += [SetEnvironmentVariable('LITE3_MUSTDO_FIRST', 'true'),
                    LogInfo(msg='real dog: LITE3_MUSTDO_FIRST true')]
    if not os.environ.get('LITE3_TURN_BACKOFF'):
        # the slow back-off off a tile before a ~180 deg turn: real dog only (caven 26 Nov 16:20Z
        # card "Off in sims only": the legless sim dog's hind end drops off the edge, 0 of 8)
        actions += [SetEnvironmentVariable('LITE3_TURN_BACKOFF', 'true'),
                    LogInfo(msg='real dog: LITE3_TURN_BACKOFF true')]
    pre, actions = actions, []      # pre: environment, set before the IMU gate and everything

    lab = lc('lab_launch').strip()
    body_imu = lc('fastlio_imu').lower() == 'body'
    # lidar_once (real dog 2026-11-24): only our own FAST-LIO (fastlio_imu:=body) can be pointed
    # at the relay's copy of /livox/lidar; the lab's would still pull its own
    lidar_once = lc('lidar_once').lower() == 'true' and lc('relay').lower() == 'true'
    if lc('lidar_once').lower() == 'true' and not (lidar_once and body_imu):
        print('[robot.launch] lidar_once:=true needs relay:=true and fastlio_imu:=body; ignored',
              flush=True)
        lidar_once = False
    if lab and lab.lower() != 'none':
        path = resolve_launch_file(lab)
        drop = Rules.split(lc('lab_drop'))
        if body_imu:
            # our own FAST-LIO and odom relay below replace the lab's
            drop += ['fast_lio', 'fastlio_mapping', 'odom_relay']
        rules = Rules(drop, Rules.split(lc('lab_keep')))
        log = lambda text: print(f'[robot.launch] {text}', flush=True)  # noqa: E731
        actions += [LogInfo(msg=f'lab base layer: {path} {lc("lab_args")}, without its SLAM/Nav2'),
                    lab_include(path, parse_args(lc('lab_args')), rules, log)]
    else:
        actions.append(LogInfo(msg='lab_launch:=none: expecting the base layer to be running already'))
    if body_imu:
        # FAST-LIO on the dog's body IMU (2026-11-21: /livox/imu at 5-20 Hz, ~1.3 s late on the
        # VC while /imu/data was a steady 200 Hz). config/fastlio_body_imu.yaml has the mount.
        cfg = os.path.join(get_package_share_directory('lite3_navigation'), 'config',
                           'fastlio_body_imu.yaml')
        actions += [
            LogInfo(msg=f'FAST-LIO on the body IMU (/imu/data re-timed), {cfg}'),
            Node(package='lite3_navigation', executable='imu_restamp', name='imu_restamp',
                 output='screen', parameters=[{'latency': float(lc('imu_latency'))}]),
            Node(package='fast_lio', executable='fastlio_mapping', name='laser_mapping',
                 output='screen', parameters=[cfg, {'use_sim_time': False}],
                 remappings=[('/Odometry', '/fastlio/odometry')] + (
                     # lidar_once: the relay's copy of /livox/lidar (one copy over the NUC link)
                     [(lc('livox_custom_topic'), '/lite3_nav/relay/livox_lidar')]
                     if lidar_once else [])),
        ]
        if lc('floor_level').lower() == 'true':
            # our relay instead of the lab's, with z held on the hall floor from the LiDAR
            # (odom_level.py: FAST-LIO z sank 5-15 cm per box step-down on the real dog)
            cloud = '/lite3_nav/relay/livox' if lc('relay').lower() == 'true' \
                else lc('lidar_topic')
            actions.append(Node(
                package='lite3_navigation', executable='odom_level', name='odom_level',
                output='screen', parameters=[{
                    'input_topic': '/fastlio/odometry', 'output_topic': '/odom',
                    'odom_frame': 'odom', 'base_frame': 'base_link', 'cloud_topic': cloud,
                    'odom_floor_z': float(lc('odom_floor_z'))}]))
        else:
            # FAST-LIO now reports base_link itself: the relay's mount is the identity
            actions.append(Node(
                package='lite3_launcher', executable='odom_relay.py', name='odom_relay',
                output='screen', parameters=[{
                    'input_topic': '/fastlio/odometry', 'output_topic': '/odom',
                    'odom_frame': 'odom', 'base_frame': 'base_link',
                    'lidar_frame': 'base_link', 'lidar_init_frame': 'lidar_init',
                    'publish_tf': True}]))

    nav_share = get_package_share_directory('lite3_navigation')
    ours = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'navigation.launch.py')),
        launch_arguments=({k: lc(k) for k in (
            'start_slam', 'start_nav2', 'lidar_topic', 'odom_floor_z', 'base_height',
            'cmd_vel_out', 'terrain_gate', 'collision_monitor', 'body_crop', 'camera', 'relay',
            'camera_stride', 'camera_max_range', 'camera_rate', 'depth_snapshot',
            'depth_source', 'depth_image_topic', 'log_level', 'lidar_once',
            'livox_custom_topic', 'snapshot_frames')} | {
                'lidar_once': str(lidar_once).lower()}).items())]
    scene = lc('scene').lower() == 'true'
    mock = lc('mock_ai').lower() == 'true'
    if scene or mock:
        # docs/SCENE_ON_DOG.md: live spotter -> /objectives/seen, mock AI servers on this host
        cross_share = get_package_share_directory('lite3_obstacle_crossing')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(cross_share, 'launch', 'scene.launch.py')),
            launch_arguments={'spotter': str(scene).lower(), 'mock_ai': str(mock).lower(),
                              'image_topic': lc('scene_image_topic'),
                              'scene_node': lc('scene_node'),
                              'room_model': lc('room_model')}.items()))
    if lc('crossing').lower() == 'true':
        cross_share = get_package_share_directory('lite3_obstacle_crossing')
        args = {'dry_run': lc('dry_run'), 'mission': lc('mission'),
                'cmd_vel_topic': lc('cmd_vel_out'), 'stairs_ai': lc('stairs_ai')}
        if lc('relay').lower() == 'true':
            # the detector reads the relayed clouds too (one copy of each over the NUC link)
            cam = ['/lite3_nav/relay/camera'] if lc('camera').lower() == 'true' else []
            clouds = cam + ['/lite3_nav/relay/livox']
            args['cloud_topics'] = ','.join(clouds)
            if not cam and lc('depth_snapshot').lower() == 'true':
                args['snapshot_topic'] = '/lite3_nav/relay/camera'
        if scene and lc('scene_node') == 'agnes':
            # Agnes's node reports M01-M05 and owns the camera: the mission reads its
            # /scene/frame copy and does not POST (one reporter, one camera copy on the link)
            args.update(scene_reader='agnes', scene_image_topic='/scene/frame')
        elif scene:
            args.update(scene_reader='dog', scene_image_topic=lc('scene_image_topic'))
        if mock:        # the mission talks to the mock servers on this host
            args.update(vlm_url='http://127.0.0.1:8000/query',
                        report_url='http://127.0.0.1:8001/task_report')
        for k in ('vlm_url', 'report_url'):
            if lc(k):
                args[k] = lc(k)
        if scene and lc('scene_node') == 'agnes':
            args.pop('report_url', None)    # scene_agnes is the one reporter (mission default '')
        ours.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(cross_share, 'launch', 'obstacle_crossing.launch.py')),
            launch_arguments=args.items()))
    if lc('drone').lower() == 'true':
        # docs/DRONE_LAUNCH.md: aim at the drone target in the final cell, launch via the RPi
        # (Node is imported at the top: a local import here made it local to the whole function,
        # and fastlio_imu:=body then failed with "local variable 'Node' referenced before assignment")
        drone = {'cmd_vel_topic': lc('cmd_vel_out'), 'target_finder': lc('drone_finder'),
                 'trigger': lc('drone_trigger'), 'confirm': lc('drone_confirm').lower() == 'true'}
        img = lc('drone_image_topic')
        if img == 'auto':
            # the colour camera copy already on the VC (scene_agnes's /scene/frame): no extra
            # stream over the NUC link; without it the camera itself, subscribed only while
            # aiming. The ball is found in any colour; the LiDAR finder backs it up.
            img = '/scene/frame' if scene and lc('scene_node') == 'agnes' else \
                '/camera/color/image_raw/compressed'
        if img and img != 'none':
            drone['image_topic'] = img
        if lc('drone_colour'):
            drone['colour_hsv'] = lc('drone_colour')
        if lc('drone_url'):
            drone['trigger_url'] = lc('drone_url')
        token_file = os.path.expanduser(lc('drone_token_file'))
        if os.path.isfile(token_file):
            drone['trigger_token_file'] = token_file
        else:
            actions.append(LogInfo(msg=f'drone: no token file {token_file}: the RPi listener '
                                       'will refuse the launch if it runs with --token'))
        ours.append(Node(package='lite3_obstacle_crossing', executable='drone_launch',
                         output='screen', parameters=[drone]))
    delay = float(lc('nav_delay'))
    actions.append(TimerAction(period=delay, actions=ours) if delay > 0 else ours[0])
    if delay <= 0:
        actions += ours[1:]
    lab_runs = lab and lab.lower() != 'none'
    if lc('imu_gate').lower() == 'true' and lab_runs:
        # FAST-LIO (in the lab base) fixes gravity and level from its first IMU samples: start it
        # only once /livox/imu is steady (lite3_navigation/imu_gate.py, real dog 2026-11-21)
        gate_topic = lc('imu_gate_topic') or ('/imu/data' if body_imu else '/livox/imu')
        gate = Node(package='lite3_navigation', executable='imu_gate', name='imu_gate',
                    output='screen', parameters=[{'topic': gate_topic}])
        return pre + [gate, RegisterEventHandler(OnProcessExit(target_action=gate,
                                                               on_exit=actions))]
    return pre + actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('lab_launch', default_value='lite3_launcher/lite3.launch.py',
                              description='lab launch file (pkg/file or path), or none'),
        DeclareLaunchArgument('lab_args', default_value='slam:=True',
                              description='arguments for the lab launch, "a:=1 b:=2"'),
        DeclareLaunchArgument('lab_drop', default_value='',
                              description='extra regexes (package/executable/node name) to drop'),
        DeclareLaunchArgument('lab_keep', default_value='',
                              description='regexes to keep although a drop rule matches'),
        DeclareLaunchArgument('nav_delay', default_value='5.0',
                              description='s to let the drivers and FAST-LIO come up first'),
        DeclareLaunchArgument('start_slam', default_value='true'),
        DeclareLaunchArgument('start_nav2', default_value='true'),
        DeclareLaunchArgument('lidar_topic', default_value='/livox/points'),
        DeclareLaunchArgument('odom_floor_z', default_value='-0.365',
                              description='z of the floor in odom (FAST-LIO: about -base_height)'),
        DeclareLaunchArgument('base_height', default_value='0.365'),
        # unit 07's lab twist_mux (dumped 2026-11-13): joystick joy_cmd_vel priority 100,
        # navigation nav_cmd_vel priority 10, output /cmd_vel. Driving through it keeps the
        # joystick on top and leaves /cmd_vel with one publisher.
        DeclareLaunchArgument('cmd_vel_out', default_value='/nav_cmd_vel',
                              description='topic Nav2 and the crossing code drive the dog on'),
        DeclareLaunchArgument('terrain_gate', default_value='false',
                              description='true: Nav2 walks through confirmed low terrain cells '
                                          '(off on the real dog since 24 Nov: box tiles are crossed '
                                          'square on by the crossing manager)'),
        DeclareLaunchArgument('collision_monitor', default_value='true',
                              description='false: field fallback if it stops the dog for no reason'),
        DeclareLaunchArgument('body_crop', default_value='true',
                              description="collision monitor LiDAR without the dog's own body"),
        DeclareLaunchArgument('camera', default_value='false',
                              description='true: costmaps, collision monitor and detector also use '
                                          'the depth camera (440 Mbit/s from the NUC per copy)'),
        DeclareLaunchArgument('relay', default_value='true',
                              description='pull each NUC cloud once (cloud_relay) and share it on the VC'),
        DeclareLaunchArgument('camera_stride', default_value='4'),
        DeclareLaunchArgument('camera_max_range', default_value='3.0'),
        DeclareLaunchArgument('camera_rate', default_value='5.0'),
        DeclareLaunchArgument('depth_snapshot', default_value='false',
                              description='depth cloud only during the ~2 s cell stops (the relay '
                                          'pulls it on demand; for stairs typing). Opt-in'),
        DeclareLaunchArgument('depth_source', default_value='points',
                              description='with depth_snapshot:=true: points (the depth cloud) '
                                          'or image (/camera/depth/image_raw, 0.6 MB, projected '
                                          'on the VC with camera_info). Opt-in fallback'),
        DeclareLaunchArgument('depth_image_topic', default_value='/camera/depth/image_raw'),
        DeclareLaunchArgument('lidar_once', default_value='true',
                              description='true (default, needs fastlio_imu:=body): the LiDAR crosses the '
                                          'NUC link once; the relay pulls /livox/lidar, passes it '
                                          'to FAST-LIO and decodes it for our nodes'),
        DeclareLaunchArgument('livox_custom_topic', default_value='/livox/lidar'),
        DeclareLaunchArgument('snapshot_frames', default_value='2',
                              description='depth_snapshot:=true: frames per cell-stop pull '
                                          '(0 = pull for the whole stop, as before 24 Nov)'),
        DeclareLaunchArgument('imu_gate', default_value='true',
                              description='wait for /livox/imu at full rate before starting the lab '
                                          'base (FAST-LIO); false: start at once'),
        DeclareLaunchArgument('imu_gate_topic', default_value='',
                              description="'' = the IMU FAST-LIO uses (/livox/imu or /imu/data)"),
        # with fastlio_imu:=body: odom z held on the hall floor from the LiDAR (odom_level.py)
        DeclareLaunchArgument('floor_level', default_value='false'),
        DeclareLaunchArgument('fastlio_imu', default_value='body',
                              description="'body' (default): run our FAST-LIO on the dog's body IMU "
                                          '(/imu/data, re-timed) instead of the lab one on /livox/imu'),
        DeclareLaunchArgument('imu_latency', default_value='0.005',
                              description='s subtracted from the body IMU arrival time'),
        DeclareLaunchArgument('dds_eth0', default_value='192.168.10.0/24',
                              description='Fast DDS only on the one local address in this subnet '
                                          '(+ loopback), 4 MB buffers. Real dog 26 Nov: with both '
                                          'addresses the lab bridge sent every topic twice and the '
                                          'IMU fell to 25 Hz under load; with 192.168.10.0/24 it '
                                          'held 200 Hz past 1 Gbit/s. 192.168.1.0/24 lets the wired '
                                          'laptop see topics (some drops at 133 Mbit/s); true = '
                                          '192.168.1.0/24; false = off (dds_profile decides)'),
        DeclareLaunchArgument('dds_profile', default_value='false',
                              description='true: Fast DDS with 4 MB socket buffers and 8 MB shared '
                                          'memory for everything this launch starts '
                                          '(config/fastdds_large_buffers.xml)'),
        DeclareLaunchArgument('crossing', default_value='false',
                              description='also start the detector and crossing manager'),
        DeclareLaunchArgument('dry_run', default_value='true',
                              description='crossing manager without gait switches'),
        DeclareLaunchArgument('mission', default_value=''),
        DeclareLaunchArgument('arena', default_value='',
                              description="A or B: the arena this run is on. The scoring server "
                                          "takes it from the slot; scene_agnes warns when a reply's "
                                          "course is not this one"),
        DeclareLaunchArgument('scene', default_value='false',
                              description='live scene spotter + SCENE reads at scan stops'),
        DeclareLaunchArgument('scene_node', default_value='agnes',
                              description="scene:=true node: 'agnes' (Agnes's scene_new5, "
                                          "reports itself) or 'spotter' (old scene_spotter)"),
        DeclareLaunchArgument('mock_ai', default_value='false',
                              description='mock VLM (:8000) + task report (:8001) on this host'),
        DeclareLaunchArgument('scene_image_topic',
                              default_value='/camera/color/image_raw/compressed'),
        DeclareLaunchArgument('room_model', default_value='off',
                              description="'clip': CLIP room guess in the spotter"),
        DeclareLaunchArgument('vlm_url', default_value='',
                              description='override the VLM query URL'),
        DeclareLaunchArgument('report_url', default_value='',
                              description='override the task report URL'),
        DeclareLaunchArgument('stairs_ai', default_value='true',
                              description='STAIRS in the AI gait (default); false = REG/RUG'),
        DeclareLaunchArgument('drone', default_value='false',
                              description='drone_launch: aim + launch after the mission, or on '
                                          'teleop l'),
        DeclareLaunchArgument('drone_finder', default_value='auto',
                              description='target finder: auto (camera colour, else LiDAR ball), '
                                          'lidar, colour, open_side, aruco'),
        DeclareLaunchArgument('drone_trigger', default_value='http',
                              description='http (RPi listener), topic (/drone/launch), none'),
        DeclareLaunchArgument('drone_url', default_value='',
                              description="RPi listener URL ('' = node default)"),
        DeclareLaunchArgument('drone_confirm', default_value='false',
                              description='true: wait for teleop f before launching (f fires '
                                          'by hand at any time either way)'),
        DeclareLaunchArgument('drone_image_topic', default_value='auto',
                              description="camera for the ball: auto (/scene/frame with "
                                          "scene:=true, else the Orbbec colour), a topic, or "
                                          "none (LiDAR only)"),
        DeclareLaunchArgument('drone_colour', default_value='',
                              description="'' or glow = lit ball in any colour; or OpenCV HSV "
                                          "ranges 'h,s,v,h,s,v;...'"),
        DeclareLaunchArgument('drone_token_file', default_value='~/drone_token',
                              description='file with the RPi listener token (not in git)'),
        DeclareLaunchArgument('log_level', default_value='info'),
        OpaqueFunction(function=setup),
    ])
