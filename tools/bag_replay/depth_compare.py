#!/usr/bin/env python3
"""Replay one real-dog bag through the obstacle detector twice, LiDAR only and LiDAR + depth
snapshots, and show what the depth snapshots changed. Offline, on the laptop: nothing on the dog.

  source /opt/ros/humble/setup.bash && source ~/lite3_ws/install/setup.bash
  python3 ~/lite3_ws/tools/bag_replay/depth_compare.py ~/d/run1

The bag needs /tf, /tf_static, /lite3_nav/relay/livox and, for the depth side,
/lite3_nav/relay/camera (the depth cloud the relay publishes at each cell stop) and
/lite3_nav/depth_snapshot (the stop trigger). Record them with the command in tools/README.md.

The detector code is read from the source tree (src/lite3_obstacle_crossing), so it is the
version the dog runs after a deploy. LITE3_GRID_SNAP etc. are passed through from the shell.

Prints, for each mode: the final tracks with type, cell, height, first step and votes; then the
differences: tracks only one mode made, type changes, and "tall terrain" tracks (a terrain type
over 0.35 m, the wall-end / furniture phantoms of 25 Nov) in each mode.
"""

import json
import math
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '..', '..'))
PKG = os.path.join(WS, 'src', 'lite3_obstacle_crossing')
CELL = 1.02
TALL = 0.35
LIDAR = '/lite3_nav/relay/livox'
CAMERA = '/lite3_nav/relay/camera'
TRIGGER = '/lite3_nav/depth_snapshot'


def run_mode(bag, mode):
    """Child process: one detector, one pass over the bag; prints one JSON line."""
    sys.path.insert(0, PKG)
    import rclpy
    from rclpy.time import Time
    from rclpy.serialization import deserialize_message
    import rosbag2_py
    from tf2_msgs.msg import TFMessage
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Float32, String

    cfg = os.path.join(PKG, 'config')
    args = ['--ros-args', '--params-file', f'{cfg}/robot_params.yaml',
            '-p', f'config_file:={cfg}/obstacles.yaml', '-p', 'use_sim_time:=true',
            '-p', f"cloud_topics:=['{LIDAR}']", '--log-level', 'warn']
    if mode == 'depth':
        args += ['-p', f'snapshot_topic:={CAMERA}']
    rclpy.init(args=args)
    from lite3_obstacle_crossing.obstacle_detector import ObstacleDetector
    node = ObstacleDetector()
    clk = node.get_clock()
    clk._set_ros_time_is_active(True)
    last = {}
    node.pub.publish = lambda msg: last.__setitem__('obs', msg)

    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    have = {t.name for t in r.get_all_topics_and_types()}
    # /mission/grid (latched, from the mission) gives the detector the cell grid for grid snap
    topics = ['/tf', '/tf_static', '/mission/grid', LIDAR] + \
        ([CAMERA, TRIGGER] if mode == 'depth' else [])
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in have]))
    stats = {'lidar': 0, 'camera': 0, 'snapshots': 0, 'have_camera': CAMERA in have,
             'have_trigger': TRIGGER in have}
    limit = float(os.environ.get('REPLAY_SECONDS', '0') or 0)
    t_first = None
    while r.has_next():
        topic, data, t_bag = r.read_next()
        t_first = t_first or t_bag
        if limit and (t_bag - t_first) / 1e9 > limit:
            break
        if topic in ('/tf', '/tf_static'):
            for ts in deserialize_message(data, TFMessage).transforms:
                if topic == '/tf_static':
                    node.tf_buffer.set_transform_static(ts, 'bag')
                else:
                    node.tf_buffer.set_transform(ts, 'bag')
            continue
        if topic == '/mission/grid':
            node.on_grid(deserialize_message(data, String))
            stats['grid'] = True
            continue
        if topic == TRIGGER:
            node.on_snapshot(deserialize_message(data, Float32))
            stats['snapshots'] += 1
            continue
        m = deserialize_message(data, PointCloud2)
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        clk.set_ros_time_override(Time.from_msg(m.header.stamp))
        if topic == CAMERA:
            if not stats['have_trigger'] and node.snap_until == 0.0:
                node.on_snapshot(Float32(data=2.0))     # no trigger recorded: each burst is one
                stats['snapshots'] += 1
            node.on_snapshot_cloud(m)
            stats['camera'] += 1
        else:
            node.on_cloud(topic, m)
            stats['lidar'] += 1
            # the node processes on a timer (min_period, ~5 Hz), not per cloud: do the same,
            # so the replay takes minutes, not tens of minutes
            if stamp - stats.get('t_proc', -1e9) < node.min_period:
                continue
        stats['t_proc'] = stamp
        try:
            node.process()
            node.end_snapshot()
        except Exception as e:                          # keep going: report it
            stats['error'] = f'{type(e).__name__}: {e}'
    node.publish()                      # the node's own 2 Hz publish: confirmed tracks as sent
    tracks = []
    extra = {t.id: t for t in node.tracker.tracks}
    for o in getattr(last.get('obs'), 'obstacles', []):
        p = o.entry_pose.position
        q = o.entry_pose.orientation
        t = extra.get(o.id)
        tracks.append({'id': o.id, 'type': o.type, 'confirmed': o.confirmed, 'x': p.x, 'y': p.y,
                       'yaw': math.degrees(2 * math.atan2(q.z, q.w)), 'step': o.entry_step_height,
                       'h': o.max_height, 'w': o.face_width, 'd': o.depth, 'obs': o.observations,
                       'votes': dict(getattr(t, 'type_votes', {}) or {}) if t else {},
                       'snap': dict(getattr(t, 'snap_votes', {}) or {}) if t else {}})
    stats['snap_count'] = node.snap_count
    stats['processed'] = node.clouds_processed
    stats['tf_waits'] = node.tf_waits
    stats['tracker'] = len(node.tracker.tracks)
    print('RESULT ' + json.dumps({'stats': stats, 'tracks': tracks}))
    node.destroy_node()
    rclpy.shutdown()


def cell(x, y):
    """Cell (row ahead, column left) from the start cell (0, 0), map origin = the start pose."""
    return (round(x / CELL), round(y / CELL))


def is_terrain(t):
    return t['type'] not in ('stairs', 'curtain', 'unknown', 'course_step') and \
        not t['type'].startswith('stairs')


def show(name, res):
    s = res['stats']
    print(f'\n== {name}: {s["lidar"]} LiDAR clouds, {s["camera"]} depth clouds in '
          f'{s["snap_count"]} snapshots' + (f'  ERROR {s["error"]}' if 'error' in s else ''))
    for t in sorted(res['tracks'], key=lambda t: t['id']):
        tall = '  << tall terrain (furniture/wall?)' if is_terrain(t) and t['h'] > TALL else ''
        votes = ', '.join(f'{k} {v}' for k, v in sorted(t['votes'].items(), key=lambda kv: -kv[1]))
        print(f'  {t["id"]:>3} {t["type"] + ("" if t["confirmed"] else "?"):<20} '
              f'cell {cell(t["x"], t["y"])} at ({t["x"]:+.2f},{t["y"]:+.2f}) '
              f'step {t["step"]:.2f} h {t["h"]:.2f} w {t["w"]:.2f} d {t["d"]:.2f} '
              f'x{t["obs"]}  [{votes}]' +
              (f' depth said {t["snap"]}' if t.get('snap') else '') + tall)


def compare(a, b):
    def key(t):
        return cell(t['x'], t['y'])
    la = {key(t): t for t in a['tracks']}
    lb = {key(t): t for t in b['tracks']}
    print('\n== Differences (by cell; cell = (rows ahead, columns left) of the start cell)')
    n = 0
    for c in sorted(set(la) | set(lb)):
        ta, tb = la.get(c), lb.get(c)
        if ta and not tb:
            print(f'  cell {c}: LiDAR only made {ta["type"]} h {ta["h"]:.2f}; depth dropped it')
        elif tb and not ta:
            print(f'  cell {c}: depth added {tb["type"]} h {tb["h"]:.2f}')
        elif ta['type'] != tb['type'] or abs(ta['h'] - tb['h']) > 0.08 or \
                abs(ta['step'] - tb['step']) > 0.04:
            print(f'  cell {c}: {ta["type"]} (h {ta["h"]:.2f}, step {ta["step"]:.2f}) -> '
                  f'{tb["type"]} (h {tb["h"]:.2f}, step {tb["step"]:.2f}) with depth')
        else:
            continue
        n += 1
    if not n:
        print('  none')
    for name, r in (('LiDAR only', a), ('LiDAR + depth', b)):
        tall = [t for t in r['tracks'] if is_terrain(t) and t['h'] > TALL]
        print(f'  {name}: {len(tall)} tall terrain tracks' +
              (': ' + ', '.join(f'{t["type"]} in {cell(t["x"], t["y"])}' for t in tall)
               if tall else ''))


def main():
    if len(sys.argv) >= 3 and sys.argv[1] == '--mode':
        run_mode(sys.argv[3], sys.argv[2])
        return
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    bag = os.path.abspath(os.path.expanduser(sys.argv[1]))
    out = {}
    for mode in ('lidar', 'depth'):
        env = dict(os.environ, ROS_LOCALHOST_ONLY='1',
                   ROS_DOMAIN_ID=os.environ.get('REPLAY_DOMAIN', '77'))
        p = subprocess.run([sys.executable, os.path.abspath(__file__), '--mode', mode, bag],
                           capture_output=True, text=True, env=env)
        line = [l for l in p.stdout.splitlines() if l.startswith('RESULT ')]
        if not line:
            sys.exit(f'{mode} replay failed:\n{p.stdout[-2000:]}\n{p.stderr[-3000:]}')
        out[mode] = json.loads(line[-1][7:])
    if not out['depth']['stats']['have_camera']:
        print(f'NOTE: no {CAMERA} in this bag, so the depth side is LiDAR only too. '
              'Record it next time (tools/README.md).')
    show('LiDAR only', out['lidar'])
    show('LiDAR + depth snapshots', out['depth'])
    compare(out['lidar'], out['depth'])


if __name__ == '__main__':
    main()
