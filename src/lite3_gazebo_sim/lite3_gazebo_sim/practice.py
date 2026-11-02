"""Run scenarios end to end and score them: did the dog find every obstacle by itself, stand on
the right approach spot, pick the right gait, and cross without a "fall"?

  ros2 run lite3_gazebo_sim practice --count 5               # 5 random layouts in Gazebo
  ros2 run lite3_gazebo_sim practice --count 20 --headless   # 20 in the fast heightfield sim
  ros2 run lite3_gazebo_sim practice --scenario my_layout.yaml

Scoring uses the simulator's ground truth, which the robot never sees:
  * approach spot: the true pose of the dog when it switches into the crossing gait, against the
    true entry of the obstacle (stairs centre / the box's low ramp side) minus cross_standoff,
  * detections: every confirmed obstacle on /obstacles must be one of the real ones (matching
    type, on or next to it); the far face of an obstacle seen after crossing it counts as the
    same obstacle, and an "unknown" track on a real obstacle is only noted,
  * the mission completes, the gait sequence is the expected one, no fall, no gait switch while
    walking.
"""

import argparse
import json
import math
import os
import subprocess
import tempfile
import threading
import time

import yaml

from .layout import SHAPES, generate, gt_entries, in_footprint, staging_spot

CROSS_STANDOFF = 0.45
TOL = dict(lateral=0.10, along=0.12, yaw_deg=6.0)
FLAT_GAITS = ('flat_slow', 'flat_medium', 'flat_fast', 'flat_crawl')


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def score(sc, report):
    """Check a run report against the scenario's ground truth. Returns (ok, problems, details)."""
    problems, details = [], {'stagings': []}
    status = report.get('status', {})
    if not report.get('complete'):
        problems.append('mission did not complete')
    if status.get('fault'):
        problems.append(f'fall: {status["fault"]}')
    expect = sc.get('expect', {}).get('gait_log')
    if expect and status.get('gait_log') != expect:
        problems.append(f'gait log {status.get("gait_log")} != expected {expect}')
    moving = [w for w in status.get('warnings', []) if 'while moving' in w]
    if moving:
        problems.append(f'gait switched while moving: {moving}')
    # approach spots
    crossed = set()
    for st in report.get('stagings', []):
        best = None
        for i, o in enumerate(sc['world']):
            for e in gt_entries(o):
                sx, sy, syaw = staging_spot(e, CROSS_STANDOFF)
                dx, dy = st['x'] - sx, st['y'] - sy
                along = math.cos(syaw) * dx + math.sin(syaw) * dy
                lateral = -math.sin(syaw) * dx + math.cos(syaw) * dy
                yaw_err = wrap_deg(st['yaw_deg'] - math.degrees(syaw))
                d = math.hypot(dx, dy)
                if best is None or d < best['dist']:
                    best = dict(obstacle=i, type=o['type'], gait=st['gait'], dist=d,
                                along=along, lateral=lateral, yaw_deg=yaw_err)
        details['stagings'].append(best)
        if best is None:
            continue
        crossed.add(best['obstacle'])
        if abs(best['lateral']) > TOL['lateral'] or abs(best['along']) > TOL['along'] \
                or abs(best['yaw_deg']) > TOL['yaw_deg']:
            problems.append(f'{best["type"]}: approach spot off by along {best["along"]:+.2f} m, '
                            f'lateral {best["lateral"]:+.2f} m, yaw {best["yaw_deg"]:+.1f} deg')
    for i, o in enumerate(sc['world']):
        if i not in crossed:
            problems.append(f'{o["type"]} {i} was never approached for a crossing')
    # detections (map frame; leg-odometry drift shifts them, so be generous on position)
    false = []
    for d in report.get('detections', {}).values():
        if not d['confirmed']:
            continue
        match = [o for o in sc['world'] if in_footprint(o, d['x'], d['y'], 0.6)]
        if not match:
            false.append(d)
        elif d['type'] == 'unknown':
            # a partial view of a real obstacle the mission never asked to cross: harmless
            details.setdefault('warnings', []).append(
                f'unknown track on a real obstacle at ({d["x"]:.2f},{d["y"]:.2f})')
        elif d['type'] not in [o['type'] for o in match]:
            problems.append(f'detected {d["type"]} at ({d["x"]:.2f},{d["y"]:.2f}) but it is a '
                            f'{match[0]["type"]}')
    if false:
        problems.append('false detections: ' + ', '.join(
            f'{d["type"]} at ({d["x"]:.2f},{d["y"]:.2f})' for d in false))
    details['detections'] = report.get('detections', {})
    return not problems, problems, details


def run(scenario_path, gazebo=True, timeout=600, log_path=None, extra_args=()):
    """Launch one scenario and record what happened. Needs a sourced workspace and rclpy."""
    import rclpy
    from lite3_obstacle_msgs.msg import ObstacleArray
    from std_msgs.msg import String

    report = {'stagings': [], 'detections': {}, 'status': {}, 'complete': False}
    started = not rclpy.ok()
    if started:
        rclpy.init()
    node = rclpy.create_node('practice_watcher')
    prev_state = ['']

    def on_status(m):
        report['status'] = json.loads(m.data)

    def on_state(m):
        s = m.data
        if s.startswith('SWITCH_GAIT:') and s != prev_state[0]:
            gait = s.split(':', 1)[1]
            st = report['status']
            if gait not in FLAT_GAITS and st:
                report['stagings'].append({'x': st['x'], 'y': st['y'], 'yaw_deg': st['yaw_deg'],
                                           'gait': gait, 't': time.monotonic()})
        prev_state[0] = s

    def on_obstacles(m):
        for o in m.obstacles:
            p = o.entry_pose.position
            report['detections'][str(o.id)] = dict(
                type=o.type, x=p.x, y=p.y, confirmed=o.confirmed, crossed=o.crossed,
                step=round(o.entry_step_height, 3), width=round(o.entry_width, 2))

    node.create_subscription(String, '/sim/status', on_status, 10)
    node.create_subscription(String, '/crossing_manager/state', on_state, 50)
    node.create_subscription(ObstacleArray, '/obstacles', on_obstacles, 10)
    stop = threading.Event()

    def spin():
        while not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)
    th = threading.Thread(target=spin, daemon=True)
    th.start()
    if gazebo:
        cmd = ['ros2', 'launch', 'lite3_gazebo_sim', 'gazebo_scenario.launch.py']
    else:
        cmd = ['ros2', 'launch', 'lite3_crossing_sim', 'sim_scenario.launch.py']
    cmd += [f'scenario:={scenario_path}', *extra_args]
    log_path = log_path or tempfile.mktemp(prefix='practice_', suffix='.log')
    t0 = time.monotonic()
    with open(log_path, 'w') as log:
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            report['timed_out'] = True
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, 2)
                try:
                    proc.wait(15)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, 9)
            # Gazebo is started by ros2 launch with ExecuteProcess; make sure it is gone
            subprocess.run(['pkill', '-f', 'ign gazebo'], check=False)
    stop.set()
    th.join(2)
    node.destroy_node()
    if started:
        rclpy.shutdown()
    report['duration'] = round(time.monotonic() - t0, 1)
    report['log'] = log_path
    with open(log_path) as f:
        report['complete'] = 'MISSION COMPLETE' in f.read()
    return report


def main(argv=None):
    ap = argparse.ArgumentParser(description='Practise random challenge-day layouts and score them.')
    ap.add_argument('--scenario', nargs='*', default=[], help='scenario files to run')
    ap.add_argument('--count', type=int, default=0, help='random layouts to generate and run')
    ap.add_argument('--seed', type=int, default=None, help='first layout seed')
    ap.add_argument('--headless', action='store_true', help='fast heightfield sim, no Gazebo')
    ap.add_argument('--out-dir', default=tempfile.gettempdir())
    ap.add_argument('--timeout', type=float, default=600)
    ap.add_argument('--nav', default='live', choices=['live', 'ground_truth', 'nav2'],
                    help='Gazebo only: live (A* stand-in on the clouds), ground_truth, or nav2 '
                         '(real slam_toolbox + Nav2 from lite3_navigation)')
    ap.add_argument('--detector-clouds', default='/camera/depth/points,/livox/lidar',
                    help='Gazebo only: comma-separated clouds for the detector')
    a = ap.parse_args(argv)
    paths = list(a.scenario)
    seed = a.seed if a.seed is not None else int(time.time()) % 100000
    for k in range(a.count):
        sc = generate(seed + k)
        p = os.path.join(a.out_dir, f'layout_{seed + k}.yaml')
        with open(p, 'w') as f:
            yaml.safe_dump(sc, f, sort_keys=False, default_flow_style=None)
        paths.append(p)
    results = []
    for p in paths:
        with open(p) as f:
            sc = yaml.safe_load(f)
        if a.headless:
            sc = dict(sc)  # the heightfield sim knows nothing about arena walls
        print(f'=== {p}', flush=True)
        extra = () if a.headless else (f'nav:={a.nav}', f'detector_clouds:={a.detector_clouds}')
        rep = run(p, gazebo=not a.headless, timeout=a.timeout, extra_args=extra,
                  log_path=p.replace('.yaml', '.headless.log' if a.headless else '.gz.log'))
        ok, problems, details = score(sc, rep)
        for s in details['stagings']:
            if s:
                print(f'  {s["type"]:12s} approach spot: along {s["along"]:+.3f} m  lateral '
                      f'{s["lateral"]:+.3f} m  yaw {s["yaw_deg"]:+.1f} deg  gait {s["gait"]}')
        for w in details.get('warnings', []):
            print(f'  note: {w}')
        print(f'  {"PASS" if ok else "FAIL"} in {rep["duration"]} s' +
              ''.join(f'\n  - {q}' for q in problems) + f'\n  log: {rep["log"]}', flush=True)
        results.append((p, ok))
    n_ok = sum(ok for _, ok in results)
    print(f'\n{n_ok}/{len(results)} layouts passed')
    return 0 if n_ok == len(results) else 1


if __name__ == '__main__':
    raise SystemExit(main())
