"""Run one Gazebo scenario like `practice` does, and record it for a preview video:
true pose/gait track, crossing + mission states, detections, the planner costmap, and two extra
Gazebo cameras spawned into the world (a chase camera following the dog, an overview camera).

  python3 tools/sim_preview/record_run.py SCENARIO.yaml OUT_DIR [--nav live|nav2] [--timeout 900]
"""
import argparse
import json
import math
import os
import subprocess
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Pose
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from lite3_gazebo_sim.practice import (score, scan_event, scanned_objectives, FLAT_GAITS,
                                       in_final_cell, wait_final_stop)
from lite3_obstacle_msgs.msg import ObstacleArray

CHASE = dict(w=640, h=360, rate=5, fov=1.2)
OVER = dict(w=800, h=450, rate=2, fov=1.05)


def bounds(sc):
    info = sc.get('arena_info')
    if info:
        return 0.0, info['cols'] * info['cell'], 0.0, info['rows'] * info['cell']
    a = sc.get('arena')
    if a:
        return a['xmin'], a['xmax'], a['ymin'], a['ymax']
    xs = [o['x'] for o in sc['world'] if 'x' in o] + [sc['start'][0]]
    ys = [o['y'] for o in sc['world'] if 'y' in o] + [sc['start'][1]]
    return min(xs) - 2, max(xs) + 2, min(ys) - 2, max(ys) + 2


def cam_sdf(name, topic, cfg, pose, kinematic):
    x, y, z, r, p, yw = pose
    plugin = (f'<plugin filename="lite3_kinematic_pose" name="lite3_gazebo_sim::KinematicPose">'
              f'<topic>/model/{name}/set_pose</topic></plugin>') if kinematic else ''
    return f'''<?xml version="1.0"?><sdf version="1.8"><model name="{name}">
<static>{'false' if kinematic else 'true'}</static>
<pose>{x} {y} {z} {r} {p} {yw}</pose><link name="link"><gravity>false</gravity>
<inertial><mass>1</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
<sensor name="cam" type="camera"><topic>{topic}</topic><update_rate>{cfg['rate']}</update_rate>
<camera><horizontal_fov>{cfg['fov']}</horizontal_fov><image><width>{cfg['w']}</width><height>{cfg['h']}</height>
<format>R8G8B8</format></image><clip><near>0.1</near><far>60</far></clip></camera></sensor>
</link>{plugin}</model></sdf>'''


def chase_pose(x, y, yaw):
    back, up, pitch = 1.9, 1.5, 0.55
    return (x - back * math.cos(yaw), y - back * math.sin(yaw), up, 0.0, pitch, yaw)


def to_pose_msg(p):
    x, y, z, r, pi, yw = p
    m = Pose()
    m.position.x, m.position.y, m.position.z = x, y, z
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(pi / 2), math.sin(pi / 2)
    cy, sy = math.cos(yw / 2), math.sin(yw / 2)
    m.orientation.w = cr * cp * cy + sr * sp * sy
    m.orientation.x = sr * cp * cy - cr * sp * sy
    m.orientation.y = cr * sp * cy + sr * cp * sy
    m.orientation.z = cr * cp * sy - sr * sp * cy
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('scenario')
    ap.add_argument('out')
    ap.add_argument('--nav', default='live')
    ap.add_argument('--timeout', type=float, default=900)
    ap.add_argument('--mission-delay', default='14.0')
    a = ap.parse_args()
    os.makedirs(os.path.join(a.out, 'frames'), exist_ok=True)
    with open(a.scenario) as f:
        sc = yaml.safe_load(f)

    rclpy.init()
    node = rclpy.create_node('viz_recorder')
    t0 = time.monotonic()
    now = lambda: round(time.monotonic() - t0, 2)  # noqa: E731
    rec = dict(track=[], states=[], mission=[], detections=[], costmaps=[], frames=[], scans=[])
    report = {'stagings': [], 'detections': {}, 'status': {}, 'complete': False, 'track': [],
              'scans': []}
    prev_state, armed = [''], [False]
    chase_pub = node.create_publisher(Pose, '/model/viz_chase/set_pose', 10)
    cyaw = [None]
    lock = threading.Lock()

    def on_status(m):
        st = json.loads(m.data)
        report['status'] = st
        t = now()
        if not rec['track'] or t - rec['track'][-1][0] >= 0.2:
            rec['track'].append((t, st['x'], st['y'], st['yaw_deg'], st['gait']))
        t_step = next((tm for tm, d in rec['mission'] if d.startswith('STEP:')), None)
        if t_step is not None and report.get('final_cell_time') is None and \
                in_final_cell(sc, st['x'], st['y']):
            # first time in the final cell; the run ends on the mission's own stop
            # (caven 2026-11-15), as in practice.py
            report['final_cell_time'] = round(t - t_step, 1)
        tr = report['track']
        if not tr or math.hypot(st['x'] - tr[-1][0], st['y'] - tr[-1][1]) > 0.2:
            tr.append((st['x'], st['y']))
        y = math.radians(st['yaw_deg'])
        if cyaw[0] is None:
            cyaw[0] = y
        d = math.atan2(math.sin(y - cyaw[0]), math.cos(y - cyaw[0]))
        cyaw[0] += 0.15 * d
        chase_pub.publish(to_pose_msg(chase_pose(st['x'], st['y'], cyaw[0])))

    def record(gait):
        st = report['status']
        if st:
            report['stagings'].append({'x': st['x'], 'y': st['y'], 'yaw_deg': st['yaw_deg'],
                                       'gait': gait, 't': now()})

    def on_state(m):
        s = m.data
        if s != prev_state[0]:
            rec['states'].append((now(), s))
        if s.startswith('APPROACH'):
            armed[0] = True
        if s.startswith('SWITCH_GAIT:') and s != prev_state[0]:
            g = s.split(':', 1)[1]
            if g not in FLAT_GAITS:
                record(g)
                armed[0] = False
        if s.startswith('CROSS:') and armed[0]:
            record(report['status'].get('gait', '?') if report['status'] else '?')
            armed[0] = False
        prev_state[0] = s

    def on_mission(m):
        if not rec['mission'] or rec['mission'][-1][1] != m.data:
            rec['mission'].append((now(), m.data))

    last_det = ['']

    def on_obstacles(m):
        cur = []
        for o in m.obstacles:
            p, q = o.entry_pose.position, o.entry_pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            d = dict(id=int(o.id), type=o.type, x=round(p.x, 3), y=round(p.y, 3),
                     yaw=round(yaw, 3), width=round(float(o.face_width), 2),
                     depth=round(float(o.depth), 2), ew=round(float(o.entry_width), 2), confirmed=bool(o.confirmed),
                     crossed=bool(o.crossed))
            cur.append(d)
            report['detections'][str(o.id)] = dict(
                type=o.type, x=p.x, y=p.y, confirmed=o.confirmed, crossed=o.crossed,
                step=round(o.entry_step_height, 3), width=round(o.entry_width, 2))
        key = json.dumps(cur, sort_keys=True)
        if key != last_det[0]:
            last_det[0] = key
            rec['detections'].append((now(), cur))

    last_cm = [-10.0]

    def on_costmap(m):
        t = now()
        if t - last_cm[0] < 2.0:
            return
        last_cm[0] = t
        g = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        k = max(1, int(round(0.1 / m.info.resolution)))
        g = g[:g.shape[0] // k * k, :g.shape[1] // k * k]
        g = g.reshape(g.shape[0] // k, k, g.shape[1] // k, k).max(axis=(1, 3)).astype(np.int8)
        fn = f'costmap_{len(rec["costmaps"]):04d}.npy'
        np.save(os.path.join(a.out, 'frames', fn), g)
        rec['costmaps'].append(dict(t=t, file=fn, res=m.info.resolution * k,
                                    ox=m.info.origin.position.x, oy=m.info.origin.position.y))

    counts = {}

    def on_image(m, cam):
        img = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.width, 3)
        n = counts.get(cam, 0)
        counts[cam] = n + 1
        fn = f'{cam}_{n:05d}.jpg'
        cv2.imwrite(os.path.join(a.out, 'frames', fn), cv2.cvtColor(img, cv2.COLOR_RGB2BGR),
                    [cv2.IMWRITE_JPEG_QUALITY, 85])
        with lock:
            rec['frames'].append((now(), cam, fn))

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    def on_scan(m):
        e = scan_event(m.data, report['status'], time.monotonic())
        report['scans'].append(e)
        rec['scans'].append((now(), dict(e)))

    node.create_subscription(String, '/mission/scan', on_scan, 10)
    node.create_subscription(String, '/sim/status', on_status, 10)
    node.create_subscription(String, '/crossing_manager/state', on_state, 50)
    node.create_subscription(String, '/mission/state', on_mission, latched)
    node.create_subscription(ObstacleArray, '/obstacles', on_obstacles, 10)
    cm_topic = '/fake_nav2/costmap' if a.nav == 'live' else '/global_costmap/costmap'
    node.create_subscription(OccupancyGrid, cm_topic, on_costmap, 1)
    node.create_subscription(Image, '/viz/chase', lambda m: on_image(m, 'chase'), 5)
    node.create_subscription(Image, '/viz/overview', lambda m: on_image(m, 'overview'), 5)
    stop = threading.Event()

    def spin():
        while not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)
    th = threading.Thread(target=spin, daemon=True)
    th.start()

    log_path = os.path.join(a.out, 'launch.log')
    cmd = ['ros2', 'launch', 'lite3_gazebo_sim', 'gazebo_scenario.launch.py',
           f'scenario:={a.scenario}', f'nav:={a.nav}', f'mission_delay:={a.mission_delay}']
    log = open(log_path, 'w')
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    # cameras: wait for the world, then spawn them
    bridge = None
    x0, x1, y0, y1 = bounds(sc)
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    L = max(x1 - x0, y1 - y0)
    sx, sy, syaw = sc['start']
    # overview: from behind the start side, high up, looking at the middle
    ang = math.pi / 2   # from the -y side: x runs left to right like the top-down map
    dist, hgt = 0.62 * L, 0.95 * L
    ox, oy = cx - dist * math.cos(ang), cy - dist * math.sin(ang)
    over_pose = (ox, oy, hgt, 0.0, math.atan2(hgt, dist), ang)
    for _ in range(120):
        r = subprocess.run(['ign', 'service', '-l'], capture_output=True, text=True)
        if '/world/course/create' in r.stdout:
            break
        time.sleep(1)
    time.sleep(2)
    for name, topic, cfg, pose, kin in (
            ('viz_chase', 'viz/chase', CHASE, chase_pose(sx, sy, math.radians(syaw)), True),
            ('viz_overview', 'viz/overview', OVER, over_pose, False)):
        p = os.path.join(a.out, f'{name}.sdf')
        with open(p, 'w') as f:
            f.write(cam_sdf(name, topic, cfg, pose, kin))
        r = subprocess.run(['ign', 'service', '-s', '/world/course/create', '--reqtype',
                            'ignition.msgs.EntityFactory', '--reptype', 'ignition.msgs.Boolean',
                            '--timeout', '10000', '--req', f'sdf_filename: "{p}"'],
                           capture_output=True, text=True)
        print('spawn', name, r.stdout.strip(), r.stderr.strip(), flush=True)
    bridge = subprocess.Popen(
        ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
         '/viz/chase@sensor_msgs/msg/Image[ignition.msgs.Image',
         '/viz/overview@sensor_msgs/msg/Image[ignition.msgs.Image',
         '/model/viz_chase/set_pose@geometry_msgs/msg/Pose]ignition.msgs.Pose',
         '--ros-args', '-r', '__node:=viz_bridge'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)

    try:
        while proc.poll() is None:
            if now() > a.timeout:
                raise subprocess.TimeoutExpired(proc.args, a.timeout)
            last = rec['mission'][-1][1] if rec['mission'] else ''
            if last in ('COMPLETE', 'FAILED'):
                # a few frames of the dog in the final cell, and did it stop there
                st = report.get('status') or {}
                if st and in_final_cell(sc, st.get('x', 0), st.get('y', 0)):
                    wait_final_stop(report, sc, timeout=6.0)
                time.sleep(1.0)
                break
            time.sleep(0.5)
    except subprocess.TimeoutExpired:
        report['timed_out'] = True
    finally:
        for pr in (proc, bridge):
            if pr and pr.poll() is None:
                os.killpg(pr.pid, 2)
                try:
                    pr.wait(15)
                except subprocess.TimeoutExpired:
                    os.killpg(pr.pid, 9)
        subprocess.run(['pkill', '-f', 'ign gazebo'], check=False)
    log.close()
    stop.set()
    th.join(2)
    report['duration'] = now()
    with open(log_path) as f:
        report['complete'] = 'MISSION COMPLETE' in f.read()
    ok, problems, details = score(sc, report)
    rec.update(scenario=sc, ok=ok, problems=problems, stagings=report['stagings'],
               scored=details['stagings'], duration=report['duration'],
               complete=report['complete'], final_status=report['status'],
               coverage=details.get('coverage'),
               credited=scanned_objectives(sc, report),
               mission_time=report.get('mission_time'))
    with open(os.path.join(a.out, 'recording.json'), 'w') as f:
        json.dump(rec, f)
    print('PASS' if ok else 'FAIL', report['duration'], problems, flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
