#!/usr/bin/env python3
"""robot_check: one-shot preflight of the ROS graph before anything moves the dog.

Run it on the group computer (or on the laptop, same ROS_DOMAIN_ID) after sourcing ROS and
the workspace:

    python3 robot_check.py                      # uses robot_params.yaml from the installed package
    python3 robot_check.py --params my_params.yaml --save check_$(date +%H%M).md
    python3 robot_check.py --listen 5           # sample topics for 5 s instead of 3

It only listens. It never publishes /cmd_vel or /simple_cmd, so it is safe to run while the
dog stands or while the other group drives.

What it checks (PASS / WARN / FAIL, exit code 1 if anything FAILs):
  * environment: ROS distro, ROS_DOMAIN_ID (expects 14), RMW, message packages installed
  * the relayed LiDAR cloud, IMU and leg odometry: present, right type, rate, frame_id, timestamp age
  * /cmd_vel and /simple_cmd: the robot driver subscribes, and /cmd_vel QoS matches ours
    (a reliable subscriber never hears a best-effort publisher, and the dog would not move)
  * who else publishes /cmd_vel (the other group, a teleop left running)
  * TF: map -> odom -> base_link, and base_link -> camera frame (prints the camera mount)
  * odom level: FAST-LIO keeps the attitude the dog started in as level. Compares odom's tilt
    with gravity from the IMU (run it with the dog standing still)
  * Nav2 navigate_to_pose action server, the /map topic, and our own nodes if running
  * optional sensors worth knowing about: /livox/points, /scan, ultrasound, RGB camera
"""

import argparse
import math
import os
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.time import Time

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None

EXPECTED_DOMAIN = os.environ.get('LITE3_DOMAIN', '14')

PASS, WARN, FAIL, INFO = 'PASS', 'WARN', 'FAIL', 'INFO'
ICON = {PASS: '[ OK ]', WARN: '[WARN]', FAIL: '[FAIL]', INFO: '[info]'}


class Report:
    def __init__(self):
        self.rows = []

    def add(self, status, what, detail=''):
        self.rows.append((status, what, detail))
        print(f'{ICON[status]} {what}' + (f': {detail}' if detail else ''), flush=True)

    def section(self, title):
        self.rows.append(('SECTION', title, ''))
        print(f'\n== {title} ==', flush=True)

    @property
    def failed(self):
        return sum(1 for r in self.rows if r[0] == FAIL)

    @property
    def warned(self):
        return sum(1 for r in self.rows if r[0] == WARN)

    def markdown(self, header):
        out = [f'# robot_check {time.strftime("%Y-%m-%d %H:%M:%S")}', '', header, '']
        for status, what, detail in self.rows:
            if status == 'SECTION':
                out += ['', f'## {what}', '', '| | Check | Detail |', '|---|---|---|']
            else:
                out.append(f'| {status} | {what} | {detail.replace("|", "/")} |')
        out += ['', f'**{self.failed} FAIL, {self.warned} WARN**', '']
        return '\n'.join(out)


def load_params(path):
    """Merge the ros__parameters of every node in robot_params.yaml into one dict."""
    defaults = {
        'cloud_topic': '/lite3_nav/relay/livox', 'global_frame': 'map', 'odom_frame': 'odom',
        'robot_frame': 'base_link', 'cmd_vel_topic': '/cmd_vel', 'cmd_vel_best_effort': False,
        'imu_topic': '/imu/data',
    }
    if not path:
        try:
            from ament_index_python.packages import get_package_share_directory
            path = os.path.join(get_package_share_directory('lite3_obstacle_crossing'),
                                'config', 'robot_params.yaml')
        except Exception:
            return defaults, None
    if yaml is None or not os.path.exists(path):
        return defaults, None
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    merged = dict(defaults)
    for node in ('obstacle_detector', 'mission_runner', 'crossing_manager'):
        merged.update((data.get(node) or {}).get('ros__parameters') or {})
    return merged, path


def get_msg_class(type_name):
    from rosidl_runtime_py.utilities import get_message
    return get_message(type_name)


class Sampler:
    """Counts messages on one topic for the listen window."""

    def __init__(self, node, topic, type_name):
        self.topic = topic
        self.count = 0
        self.first = None
        self.first_wall = None
        self.last_wall = None
        self.acc_sum = [0.0, 0.0, 0.0]   # sum of linear_acceleration (Imu topics)
        self.acc_n = 0
        qos = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.sub = node.create_subscription(get_msg_class(type_name), topic, self.cb, qos)
        self.node = node

    def cb(self, msg):
        now = time.monotonic()
        if self.first is None:
            self.first = msg
            self.first_wall = now
            self.first_ros_now = self.node.get_clock().now()
        self.count += 1
        self.last_wall = now
        a = getattr(msg, 'linear_acceleration', None)
        if a is not None:
            self.acc_sum = [self.acc_sum[0] + a.x, self.acc_sum[1] + a.y, self.acc_sum[2] + a.z]
            self.acc_n += 1

    def rate(self):
        if self.count < 2:
            return 0.0
        return (self.count - 1) / max(self.last_wall - self.first_wall, 1e-6)


def stamp_age(sampler):
    """Seconds between the first message's header stamp and our clock when it arrived."""
    h = getattr(sampler.first, 'header', None)
    if h is None:
        return None
    stamp = Time.from_msg(h.stamp)
    if stamp.nanoseconds == 0:
        return None
    return (sampler.first_ros_now - stamp).nanoseconds / 1e9


def quat_to_rpy(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def rotate(q, v):
    """Rotate vector v by quaternion q."""
    x, y, z, w = q.x, q.y, q.z, q.w
    vx, vy, vz = v
    # t = 2 * cross(q.xyz, v); v' = v + w * t + cross(q.xyz, t)
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty), vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


def check_odom_level(rep, tf_buffer, odom_base, imu, robot_frame, warn_deg=3.0, fail_deg=6.0):
    """Is odom level? FAST-LIO takes the attitude the dog had at start-up as level. The cells1
    bag was started with the dog on the triangles cell: odom was 11.6 deg off gravity for the
    whole run, so every height (obstacle steps, costmap obstacle heights) was off by about
    distance * tan(tilt)."""
    what = 'odom level (vs gravity from the IMU)'
    if imu is None or imu[0].acc_n == 0:
        rep.add(WARN, what, 'no IMU messages: cannot check')
        return
    s = imu[0]
    acc = [v / s.acc_n for v in s.acc_sum]
    g = math.sqrt(sum(v * v for v in acc))
    if not 8.0 < g < 11.6:
        rep.add(WARN, what, f'mean IMU acceleration {g:.1f} m/s^2, not about 9.8: is the dog moving?')
        return
    frame = getattr(s.first.header, 'frame_id', '') or robot_frame
    if frame != robot_frame:
        try:   # IMU mounted in its own frame: turn its reading into base_link
            m = tf_buffer.lookup_transform(robot_frame, frame, Time(), timeout=Duration(seconds=0.5))
            acc = list(rotate(m.transform.rotation, acc))
        except Exception:  # noqa: BLE001
            rep.add(WARN, what, f'no TF {robot_frame} -> {frame} (the IMU frame): cannot check')
            return
    from lite3_obstacle_crossing.geometry import odom_tilt_error
    q = odom_base.transform.rotation
    err = odom_tilt_error((q.x, q.y, q.z, q.w), acc)
    ar, ap = math.degrees(math.atan2(acc[1], acc[2])), math.degrees(math.atan2(-acc[0], math.hypot(acc[1], acc[2])))
    detail = (f'odom is {err:.1f} deg off gravity (the IMU says the dog stands at roll {ar:.0f}, '
              f'pitch {ap:.0f} deg)')
    if err >= warn_deg:
        detail += ('. FAST-LIO started while the dog was tilted: stand it on flat floor and restart '
                   'the lab launch, or every height the detector and the costmaps see is off '
                   f'(by {100 * math.tan(math.radians(err)):.0f} cm per metre)')
    rep.add(FAIL if err >= fail_deg else WARN if err >= warn_deg else PASS, what, detail)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--params', default='', help='robot_params.yaml (default: installed copy)')
    ap.add_argument('--listen', type=float, default=3.0, help='seconds to sample topics')
    ap.add_argument('--discovery', type=float, default=3.0, help='seconds to wait for discovery')
    ap.add_argument('--save', default='', help='write a markdown report to this file')
    args = ap.parse_args()

    rep = Report()
    p, params_path = load_params(args.params)

    rep.section('Environment')
    distro = os.environ.get('ROS_DISTRO', '')
    rep.add(PASS if distro else FAIL, 'ROS sourced', distro or 'ROS_DISTRO unset: source /opt/ros/<distro>/setup.bash')
    dom = os.environ.get('ROS_DOMAIN_ID', '0')
    rep.add(PASS if dom == EXPECTED_DOMAIN else WARN, 'ROS_DOMAIN_ID',
            dom + ('' if dom == EXPECTED_DOMAIN else f' (group 14 expects {EXPECTED_DOMAIN})'))
    rep.add(INFO, 'RMW_IMPLEMENTATION', os.environ.get('RMW_IMPLEMENTATION', '(default)'))
    if os.environ.get('ROS_LOCALHOST_ONLY') == '1':
        rep.add(WARN, 'ROS_LOCALHOST_ONLY=1', 'this machine will not see the robot')
    rep.add(INFO, 'params file', params_path or 'not found, using built-in defaults')
    for mod, why in [('transfer_interfaces.msg', 'needed for /simple_cmd (gait switches)'),
                     ('nav2_msgs.action', 'needed for Nav2 goals'),
                     ('lite3_obstacle_msgs.msg', 'our messages: is the workspace sourced?')]:
        try:
            __import__(mod)
            rep.add(PASS, f'import {mod}')
        except Exception:
            rep.add(FAIL, f'import {mod}', why)

    try:
        from ament_index_python.packages import get_package_share_directory as _share
    except Exception:  # noqa: BLE001
        _share = None
    if _share:
        for pkg, why in [('slam_toolbox', 'online mapping (lite3_navigation)'),
                         ('pointcloud_to_laserscan', 'Mid-360 -> /scan for SLAM'),
                         ('nav2_mppi_controller', 'MPPI controller'),
                         ('nav2_smac_planner', 'Smac 2D planner'),
                         ('nav2_collision_monitor', 'collision monitor'),
                         ('lite3_navigation', 'our SLAM + Nav2 launch: is the workspace sourced?')]:
            try:
                _share(pkg)
                rep.add(PASS, f'package {pkg}')
            except Exception:  # noqa: BLE001
                rep.add(WARN, f'package {pkg}', f'not found: needed for {why}. '
                        'apt install ros-humble-<name with dashes>')

    rclpy.init()
    node = Node('robot_check')
    import tf2_ros
    tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10))
    tf2_ros.TransformListener(tf_buffer, node)

    end = time.monotonic() + args.discovery
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    topics = dict(node.get_topic_names_and_types())

    rep.section(f'Topics ({len(topics)} visible)')
    if not [t for t in topics if t not in ('/rosout', '/parameter_events')]:
        rep.add(FAIL, 'graph looks empty',
                'wrong ROS_DOMAIN_ID, robot drivers down (restart lite3.service on the system computer), or network/firewall')

    # since 20-24 Nov the detector reads the relay (cloud_relay is the one subscriber of the
    # NUC's clouds) and the camera is off by default: the relayed LiDAR is the required cloud,
    # the camera's only checked when it's on
    clouds = ['/lite3_nav/relay/livox']
    p['cloud_topic'] = clouds[0]
    sensors = [
        # topic, expected type, required, min Hz, label
        *[(c, 'sensor_msgs/msg/PointCloud2', True, 3.0, 'obstacle_detector input (relay)')
          for c in clouds],
        ('/camera/depth/points', 'sensor_msgs/msg/PointCloud2', False, 3.0,
         'depth camera (off unless camera:=true)'),
        (p['imu_topic'], 'sensor_msgs/msg/Imu', True, 50.0, 'IMU (tilt abort)'),
        ('/leg_odom2', 'nav_msgs/msg/Odometry', False, 10.0, 'leg odometry'),
        ('/map', 'nav_msgs/msg/OccupancyGrid', False, 0.0, 'Nav2 map'),
        ('/livox/points', 'sensor_msgs/msg/PointCloud2', False, 5.0,
         'Mid-360 LiDAR (SLAM, costmaps; livox driver xfer_format 0 = PointCloud2)'),
        ('/scan', 'sensor_msgs/msg/LaserScan', False, 5.0, '2D scan'),
        ('/us_publisher/ultrasound_distance', None, False, 1.0, 'ultrasound'),
    ]
    samplers = {}
    for topic, typ, required, min_hz, label in sensors:
        if topic not in topics:
            rep.add(FAIL if required else INFO, f'{topic} ({label})',
                    'missing' + (': fix the name in robot_params.yaml' if required else ''))
            continue
        actual = topics[topic][0]
        if typ and actual != typ:
            rep.add(FAIL if required else WARN, f'{topic} type', f'{actual}, expected {typ}')
            continue
        if topic == '/map':
            rep.add(PASS, f'{topic} ({label})', f'{node.count_publishers(topic)} publisher(s)')
            continue
        samplers[topic] = (Sampler(node, topic, actual), required, min_hz, label)

    # camera topics are informative: list what the Orbbec driver exposes
    cam = sorted(t for t in topics if t.startswith('/camera') or 'orbbec' in t or 'gemini' in t)
    if cam:
        rep.add(INFO, 'camera topics', ', '.join(cam[:12]) + (' ...' if len(cam) > 12 else ''))

    end = time.monotonic() + args.listen
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)

    cloud_frame = None
    for topic, (s, required, min_hz, label) in samplers.items():
        if s.count == 0:
            rep.add(FAIL if required else WARN, f'{topic} ({label})',
                    f'{node.count_publishers(topic)} publisher(s) but no messages in {args.listen:.0f} s')
            continue
        hz = s.rate()
        frame = getattr(getattr(s.first, 'header', None), 'frame_id', '')
        age = stamp_age(s)
        detail = f'{hz:.1f} Hz, frame "{frame}"'
        if age is not None:
            detail += f', stamp age {age * 1000:.0f} ms'
        status = PASS if hz >= min_hz * 0.7 else WARN
        if age is not None and abs(age) > 0.5:
            status = WARN
            detail += ' (clock offset or big lag: TF lookups will fail. Check time sync / chrony)'
        if topic == p['cloud_topic']:
            cloud_frame = frame
            m = s.first
            fields = [f.name for f in m.fields]
            detail += f', {m.width}x{m.height} pts, fields {fields}'
            if not {'x', 'y', 'z'} <= set(fields):
                status = FAIL
        rep.add(status, f'{topic} ({label})', detail)

    rep.section('Command topics')
    for topic, typ, label in [(p['cmd_vel_topic'], 'geometry_msgs/msg/Twist', 'velocity'),
                              ('/simple_cmd', 'transfer_interfaces/msg/MotionSimpleCMD', 'gait/mode')]:
        if topic not in topics:
            rep.add(FAIL, f'{topic} ({label})', 'nobody subscribes or publishes: is the robot driver (transfer) running?')
            continue
        subs = node.get_subscriptions_info_by_topic(topic)
        subs = [i for i in subs if i.node_name != 'robot_check']
        if not subs:
            rep.add(FAIL, f'{topic} subscribers', 'none: commands would go nowhere')
            continue
        names = ', '.join(sorted({i.node_namespace.rstrip('/') + '/' + i.node_name for i in subs}))
        rep.add(PASS, f'{topic} subscribers', names)
        if topics[topic][0] != typ:
            rep.add(FAIL, f'{topic} type', f'{topics[topic][0]}, expected {typ}')
        if topic == p['cmd_vel_topic']:
            reliable = [i for i in subs if i.qos_profile.reliability == ReliabilityPolicy.RELIABLE]
            if p['cmd_vel_best_effort'] and reliable:
                rep.add(FAIL, f'{topic} QoS', 'a subscriber is RELIABLE but we publish BEST_EFFORT: '
                        'set cmd_vel_best_effort: false in robot_params.yaml')
            else:
                rep.add(PASS, f'{topic} QoS', 'matches cmd_vel_best_effort='
                        + str(p['cmd_vel_best_effort']).lower())
            pubs = [i for i in node.get_publishers_info_by_topic(topic) if i.node_name != 'robot_check']
            if pubs:
                rep.add(WARN if len(pubs) > 1 else INFO, f'{topic} publishers right now',
                        ', '.join(sorted({i.node_name for i in pubs}))
                        + ('. More than one: make sure the other group and teleop are stopped' if len(pubs) > 1 else ''))
    for t in ('/cmd_vel_corrected', '/cmd_vel_nav', '/cmd_vel_smoothed'):
        if t in topics:
            rep.add(INFO, f'{t} exists', 'not ours (our Nav2 uses /lite3_nav/*): a lab smoother/mux topic. '
                    'If twist_mux reads it, nothing of ours should publish there')

    rep.section('TF')
    g, o, r = p['global_frame'], p['odom_frame'], p['robot_frame']
    pairs = [(o, r, True), (g, o, True), (g, r, True)]
    if cloud_frame:
        pairs.append((r, cloud_frame, True))
    for parent, child, required in pairs:
        try:
            tf = tf_buffer.lookup_transform(parent, child, Time(), timeout=Duration(seconds=1.0))
            t = tf.transform.translation
            rr, pp, yy = (math.degrees(a) for a in quat_to_rpy(tf.transform.rotation))
            detail = f'xyz ({t.x:.2f}, {t.y:.2f}, {t.z:.2f}) rpy ({rr:.0f}, {pp:.0f}, {yy:.0f}) deg'
            if child == cloud_frame:
                # the cloud frame may be optical (z forward) or ROS-style (x forward): report the
                # camera's viewing axis whichever it is
                q = tf.transform.rotation
                optical = 'optical' in child
                ax = (0, 0, 1) if optical else (1, 0, 0)
                v = rotate(q, ax)
                down = math.degrees(math.asin(max(-1.0, min(1.0, -v[2]))))
                detail = (f'camera {t.z:.2f} m above base_link, {t.x:.2f} m forward, '
                          f'looking {down:.0f} deg below horizontal ({"optical" if optical else "x-forward"} frame). '
                          'Check against a tape measure and the real tilt')
            if (parent, child) == (o, r):
                detail += (f'. For lite3_navigation: odom_floor_z = {t.z:.2f} - base_height '
                           f'(floor to body centre, about 0.30)')
            rep.add(PASS, f'{parent} -> {child}', detail)
            if (parent, child) == (g, o):
                # our slam_toolbox tracks base_flat, so map -> odom must stay level with no z.
                # Tilt or z here means the lab SLAM is (also) running, or flat_base isn't.
                tilt = max(abs(rr), abs(pp))
                st = PASS if tilt < 1.0 and abs(t.z) < 0.03 else (WARN if tilt < 3.0 else FAIL)
                rep.add(st, f'{g} -> {o} level',
                        f'tilt {tilt:.1f} deg, z {t.z:.2f} m' + ('' if st == PASS else
                        ': only our SLAM (on base_flat) may publish map -> odom. Check '
                        '`ros2 run tf2_ros tf2_monitor map odom` for the publisher and that '
                        'flat_base runs'))
            if (parent, child) == (o, r):
                check_odom_level(rep, tf_buffer, tf, samplers.get(p['imu_topic']), r)
        except Exception as e:  # noqa: BLE001
            hint = {
                (g, o): 'no map -> odom: start our SLAM (lite3_navigation robot.launch.py)',
                (o, r): 'no odometry TF: robot driver down?',
            }.get((parent, child), type(e).__name__)
            rep.add(FAIL if required else WARN, f'{parent} -> {child}', hint)
    try:
        frames = tf_buffer.all_frames_as_yaml()
        n = frames.count('parent:')
        rep.add(INFO, 'frames in TF tree', str(n))
    except Exception:
        pass

    rep.section('Nav2 and our nodes')
    try:
        from nav2_msgs.action import NavigateToPose
        ac = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        ok = ac.wait_for_server(timeout_sec=2.0)
        rep.add(PASS if ok else FAIL, 'navigate_to_pose action server',
                '' if ok else 'not found: start lite3_navigation robot.launch.py first')
    except Exception as e:  # noqa: BLE001
        rep.add(FAIL, 'navigate_to_pose', f'cannot check ({e})')
    try:
        from lite3_obstacle_msgs.action import CrossObstacle
        ac2 = ActionClient(node, CrossObstacle, 'cross_obstacle')
        ok = ac2.wait_for_server(timeout_sec=1.0)
        rep.add(PASS if ok else INFO, 'cross_obstacle action server',
                'crossing_manager running' if ok else 'not running (fine before launch)')
    except Exception:
        pass
    if '/obstacles' in topics:
        rep.add(INFO, '/obstacles', f'{node.count_publishers("/obstacles")} publisher(s): obstacle_detector running')
    nodes = sorted(n for n, _ in node.get_node_names_and_namespaces() if n != 'robot_check')
    rep.add(INFO, f'{len(nodes)} nodes', ', '.join(nodes[:30]) + (' ...' if len(nodes) > 30 else ''))
    # robot.launch.py: one SLAM, one Nav2, ours. Two of these = the lab's Nav2/SLAM still runs.
    for name in ('slam_toolbox', 'bt_navigator', 'controller_server', 'planner_server',
                 'pointcloud_to_laserscan', 'lidar_to_scan', 'amcl', 'map_server'):
        n = nodes.count(name)
        if n > 1 or (name in ('amcl', 'map_server', 'pointcloud_to_laserscan') and n):
            rep.add(FAIL, f'node {name}', f'{n} running: the lab launch still starts its SLAM/Nav2. '
                    'Use robot.launch.py instead of lite3.launch.py (lab_launch_report shows what it drops)')
    if 'slam_toolbox' in nodes:
        rep.add(PASS if 'flat_base' in nodes else WARN, 'flat_base',
                'running' if 'flat_base' in nodes else
                'not running: slam_toolbox needs base_flat (start lite3_navigation navigation.launch.py)')
    if 'twist_mux' in nodes:
        rep.add(INFO, 'twist_mux', 'running: `ros2 param dump /twist_mux` lists its inputs, priorities and '
                'output. robot.launch.py cmd_vel_out:=<input> routes Nav2 + crossing through it')

    print(f'\n{rep.failed} FAIL, {rep.warned} WARN')
    if args.save:
        header = (f'host `{os.uname().nodename}`, ROS_DOMAIN_ID {dom}, distro {distro}, '
                  f'params `{params_path}`')
        with open(args.save, 'w') as f:
            f.write(rep.markdown(header))
        print(f'report saved to {args.save}')
    node.destroy_node()
    rclpy.try_shutdown()
    return 1 if rep.failed else 0


if __name__ == '__main__':
    sys.exit(main())
