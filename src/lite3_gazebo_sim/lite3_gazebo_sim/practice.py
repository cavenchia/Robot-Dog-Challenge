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

from lite3_obstacle_crossing.names import DETECTED_AS, TERRAIN, thing_name

from . import arena as arena_mod
from .layout import SHAPES, generate, gt_entries, in_footprint, staging_spot

CROSS_STANDOFF = 0.45
TOL = dict(lateral=0.10, along=0.12, yaw_deg=6.0)
FLAT_GAITS = ('flat_slow', 'flat_medium', 'flat_fast', 'flat_crawl')


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


# arena runs: how far off an approach spot may be, per obstacle (thing name, docs/NAMING.md)
ARENA_TOL = {'stairs': dict(lateral=0.10, along=0.15, yaw_deg=6.0),
             'curtain': dict(lateral=0.15, along=0.20, yaw_deg=8.0),
             **{t: dict(lateral=0.45, along=0.15, yaw_deg=8.0) for t in TERRAIN}}


def right_type(thing, detected):
    """Is `detected` (a detector type) a right answer for `thing` (a thing name)?"""
    return detected in DETECTED_AS.get(thing, (thing,))


def score_arena(sc, report):
    """Walled-arena run (explore + exit): every obstacle crossed from a good approach spot in the
    right gait, no fall, no collision, out through the exit, no false obstacles."""
    problems, details = [], {'stagings': []}
    status = report.get('status', {})
    if not report.get('complete'):
        problems.append('mission did not complete')
    if status.get('fault'):
        problems.append(f'fall: {status["fault"]}')
    if status.get('collisions'):
        problems.append(f'{status["collisions"]} collision(s) with walls or posts')
    moving = [w for w in status.get('warnings', []) if 'while moving' in w]
    if moving:
        problems.append(f'gait switched while moving: {moving}')
    gts = arena_mod.gt_obstacles(sc)
    crossed = set()
    for st in report.get('stagings', []):
        best = None
        for i, kind, ents in gts:
            for e in ents:
                sx, sy, syaw = staging_spot(e, CROSS_STANDOFF)
                dx, dy = st['x'] - sx, st['y'] - sy
                d = math.hypot(dx, dy)
                if best is None or d < best['dist']:
                    best = dict(obstacle=i, type=kind, gait=st['gait'], dist=d,
                                along=math.cos(syaw) * dx + math.sin(syaw) * dy,
                                lateral=-math.sin(syaw) * dx + math.cos(syaw) * dy,
                                yaw_deg=wrap_deg(st['yaw_deg'] - math.degrees(syaw)))
        if best is None or best['dist'] > 1.0:
            problems.append(f'crossing started at ({st["x"]:.2f},{st["y"]:.2f}) in {st["gait"]}, '
                            'not at any obstacle')
            continue
        details['stagings'].append(best)
        crossed.add(best['obstacle'])
        tol = ARENA_TOL.get(best['type'], TOL)
        if abs(best['lateral']) > tol['lateral'] or abs(best['along']) > tol['along'] \
                or abs(best['yaw_deg']) > tol['yaw_deg']:
            problems.append(f'{best["type"]}: approach spot off by along {best["along"]:+.2f} m, '
                            f'lateral {best["lateral"]:+.2f} m, yaw {best["yaw_deg"]:+.1f} deg')
        want = arena_mod.EXPECT_GAIT.get(best['type'])
        if isinstance(want, str):
            want = (want,)
        if want and best['gait'] not in want:
            problems.append(f'{best["type"]} crossed in {best["gait"]}, expected {want}')
    track = report.get('track', [])
    for i, kind, ents in gts:
        if i in crossed:
            continue
        # a cell straight after another one (back to back) has no line-up spot of its own: it
        # counts when the dog walked through its far half (and didn't fall: checked above)
        (fx, fy, yaw), _ = ents
        o = sc['world'][i]
        d, half = o.get('depth', arena_mod.DEPTH[kind]), o.get('width', 1.1) / 2
        c, sn = math.cos(yaw), math.sin(yaw)
        inside = sum(1 for x, y in track
                     if 0.5 * d <= c * (x - fx) + sn * (y - fy) <= d
                     and abs(-sn * (x - fx) + c * (y - fy)) < half)
        if kind in TERRAIN and inside >= 2:
            details.setdefault('walked_through', []).append(kind)
            continue
        problems.append(f'{kind} {i} was never crossed')
    if status.get('turn_deg') is not None:
        details['turning'] = (f'{status["turn_deg"]:.0f} deg turned in all, '
                              f'{status.get("turn_on_terrain_deg", 0):.0f} deg of it on terrain')
    info = sc.get('arena_info', {})
    ex = info.get('exit')
    if ex and status:
        top = info['rows'] * info['cell']
        if not (status.get('y', 0) > top + 0.3 and abs(status.get('x', 0) - ex[0]) < info['cell']):
            problems.append(f'did not leave through the exit (ended at '
                            f'({status.get("x", 0):.2f},{status.get("y", 0):.2f}))')
    # objectives (QR codes, scenes): the camera faced each one from close enough
    objs = sc.get('objectives', [])
    if objs:
        seen = [k for k, o in enumerate(objs)
                if objective_seen(o, report.get('views', []), _walls(sc))]
        details['objectives'] = f'{len(seen)}/{len(objs)} scanned'
        for k, o in enumerate(objs):
            if k not in seen:
                problems.append(f'{o["type"]} at ({o["x"]:.2f},{o["y"]:.2f}) never scanned')
    # coverage: share of cells the dog stood in
    if info:
        c = info['cell']
        cells = {(int(x // c), int(y // c)) for x, y in report.get('track', [])
                 if 0 <= x < info['cols'] * c and 0 <= y < info['rows'] * c}
        details['coverage'] = f'{len(cells)}/{info["cols"] * info["rows"]} cells'
    false = []
    h_step = sc.get('crossing_params', {}).get('walk_gait') == 'rug_h_step'
    for d in report.get('detections', {}).values():
        if not d['confirmed'] or d['type'] in ('unknown', 'blocked'):
            continue
        kind = arena_mod.near_obstacle(sc, d['x'], d['y'])
        if kind is None:
            false.append(d)
        elif not right_type(kind, d['type']):
            msg = f'detected {d["type"]} at ({d["x"]:.2f},{d["y"]:.2f}) but it is a {kind}'
            if h_step:
                # everything is crossed in H-Step on these courses: a wrong label doesn't change
                # the gait, so it is a note, not a failure
                details.setdefault('warnings', []).append(msg)
            else:
                problems.append(msg)
    if false:
        problems.append('false detections: ' + ', '.join(
            f'{d["type"]} at ({d["x"]:.2f},{d["y"]:.2f})' for d in false))
    details['detections'] = report.get('detections', {})
    return not problems, problems, details


def _walls(sc):
    return [(o['x1'], o['y1'], o['x2'], o['y2']) for o in sc['world'] if o['type'] == 'wall']


def _crosses(a, b, w):
    """Does segment a-b cross wall segment w (x1, y1, x2, y2)?"""
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    c, d = (w[0], w[1]), (w[2], w[3])
    return side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0


def objective_seen(o, views, walls, max_dist=2.0, half_fov=35.0, max_incidence=60.0):
    """Did the camera (on the dog's nose, looking ahead) face objective o from within max_dist,
    with o inside half_fov of the view direction, o's face turned towards the dog, and no wall
    in between? views: [(x, y, yaw_deg)]."""
    fy = math.radians(o.get('yaw_deg', 0.0))
    for x, y, yaw in views:
        cx, cy = x + 0.25 * math.cos(math.radians(yaw)), y + 0.25 * math.sin(math.radians(yaw))
        dx, dy = o['x'] - cx, o['y'] - cy
        d = math.hypot(dx, dy)
        if d > max_dist or d < 0.3:
            continue
        if abs(wrap_deg(math.degrees(math.atan2(dy, dx)) - yaw)) > half_fov:
            continue
        # the face points out of the wall: the dog must be in front of it
        if -(dx * math.cos(fy) + dy * math.sin(fy)) / d < math.cos(math.radians(max_incidence)):
            continue
        p = (o['x'] + 0.05 * math.cos(fy), o['y'] + 0.05 * math.sin(fy))
        if any(_crosses((cx, cy), p, w) for w in walls):
            continue
        return True
    return False


def score(sc, report):
    """Check a run report against the scenario's ground truth. Returns (ok, problems, details)."""
    if sc.get('expect', {}).get('arena'):
        return score_arena(sc, report)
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
                    best = dict(obstacle=i, type=thing_name(o), gait=st['gait'], dist=d,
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
        elif not any(right_type(thing_name(o), d['type']) for o in match):
            problems.append(f'detected {d["type"]} at ({d["x"]:.2f},{d["y"]:.2f}) but it is a '
                            f'{thing_name(match[0])}')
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

    report = {'stagings': [], 'detections': {}, 'status': {}, 'complete': False, 'track': [],
              'views': []}
    started = not rclpy.ok()
    if started:
        rclpy.init()
    node = rclpy.create_node('practice_watcher')
    prev_state = ['']
    armed = [False]       # between APPROACH and the first crossing step

    def on_status(m):
        report['status'] = json.loads(m.data)
        st, tr = report['status'], report['track']
        if not tr or math.hypot(st['x'] - tr[-1][0], st['y'] - tr[-1][1]) > 0.2:
            tr.append((st['x'], st['y']))
        vw = report['views']
        if not vw or math.hypot(st['x'] - vw[-1][0], st['y'] - vw[-1][1]) > 0.1 or \
                abs(wrap_deg(st['yaw_deg'] - vw[-1][2])) > 10.0:
            vw.append((st['x'], st['y'], st['yaw_deg']))

    def record(gait):
        st = report['status']
        if st:
            report['stagings'].append({'x': st['x'], 'y': st['y'], 'yaw_deg': st['yaw_deg'],
                                       'gait': gait, 't': time.monotonic()})

    def on_state(m):
        s = m.data
        if s.startswith('APPROACH') or s.startswith('SQUARE_UP'):
            armed[0] = True
        if s.startswith('SWITCH_GAIT:') and s != prev_state[0]:
            gait = s.split(':', 1)[1]
            # only the switch for a crossing: chains, back-outs and the walking gait come later
            if gait not in FLAT_GAITS and armed[0]:
                record(gait)
                armed[0] = False
        if s.startswith('CROSS:') and armed[0]:
            # crossed in the flat gait (a curtain): no gait switch to record it by
            record(report['status'].get('gait', '?') if report['status'] else '?')
            armed[0] = False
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
    ap.add_argument('--arenas', type=int, default=0,
                    help='random walled arenas (explore + exit) to generate and run, Gazebo + nav2')
    ap.add_argument('--seed', type=int, default=None, help='first layout seed')
    ap.add_argument('--headless', action='store_true', help='fast heightfield sim, no Gazebo')
    ap.add_argument('--out-dir', default=tempfile.gettempdir())
    ap.add_argument('--timeout', type=float, default=600)
    ap.add_argument('--nav', default='live', choices=['live', 'ground_truth', 'nav2'],
                    help='Gazebo only: live (A* stand-in on the clouds), ground_truth, or nav2 '
                         '(real slam_toolbox + Nav2 from lite3_navigation)')
    ap.add_argument('--detector-clouds', default='/camera/depth/points,/livox/points',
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
    for k in range(a.arenas):
        sc = arena_mod.generate(seed + k)
        p = os.path.join(a.out_dir, f'arena_{seed + k}.yaml')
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
        for k in ('turning', 'objectives', 'coverage'):
            if k in details:
                print(f'  {k}: {details[k]}')
        print(f'  {"PASS" if ok else "FAIL"} in {rep["duration"]} s' +
              ''.join(f'\n  - {q}' for q in problems) + f'\n  log: {rep["log"]}', flush=True)
        results.append((p, ok))
    n_ok = sum(ok for _, ok in results)
    print(f'\n{n_ok}/{len(results)} layouts passed')
    return 0 if n_ok == len(results) else 1


if __name__ == '__main__':
    raise SystemExit(main())
