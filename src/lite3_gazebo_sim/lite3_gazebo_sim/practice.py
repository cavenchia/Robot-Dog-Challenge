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


def final_cell(sc):
    """(xmin, xmax, ymin, ymax) of the arena's last cell, the one inside the exit opening, or
    None. TA clarification 2026-11-13: the ground run is over (and timed) when the dog reaches
    the final cell; going on through the opening beyond it is allowed but not needed."""
    info = sc.get('arena_info', {})
    ex = info.get('exit')
    if not ex or 'rows' not in info:
        return None
    c = info['cell']
    top = info['rows'] * c
    x0 = math.floor(ex[0] / c) * c
    if info.get('final_outside'):
        # the real course: the final cell is the walled cell outside, past the exit gap
        return (x0, x0 + c, top, top + c)
    return (x0, x0 + c, top - c, top)


def in_final_cell(sc, x, y, margin=0.3):
    """The dog's centre at least margin into the final cell (the body mostly in it), or out
    through the opening beyond it."""
    fc = final_cell(sc)
    if fc is None:
        return False
    x0, x1, y0, y1 = fc
    return x0 < x < x1 and y > y0 + margin


def wait_final_stop(report, sc, timeout=12.0, still=2.0):
    """After the dog reaches the final cell: did it stop there on its own (booklet v5, +10)?
    It counts once the dog has stood still (5 cm) in the final cell for `still` s within
    `timeout` s of arriving. Sets report['final_stop']."""
    end = time.monotonic() + timeout
    since, ref = None, None
    report['final_stop'] = False
    while time.monotonic() < end:
        st = report.get('status') or {}
        x, y = st.get('x'), st.get('y')
        if x is None:
            time.sleep(0.2)
            continue
        if not in_final_cell(sc, x, y) or ref is None or \
                math.hypot(x - ref[0], y - ref[1]) > 0.05:
            ref, since = (x, y), time.monotonic()
        elif in_final_cell(sc, x, y) and time.monotonic() - since >= still:
            report['final_stop'] = True
            return True
        time.sleep(0.2)
    return False


def score_arena(sc, report):
    """Walled-arena run (explore + exit): every obstacle crossed from a good approach spot in the
    right gait, no fall, no collision, out through the exit, no false obstacles."""
    problems, details = [], {'stagings': []}
    status = report.get('status', {})
    if not report.get('complete') and report.get('final_cell_time') is None:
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
        best, best_yaw = None, None
        for i, kind, ents in gts:
            for e in ents:
                sx, sy, syaw = staging_spot(e, CROSS_STANDOFF)
                dx, dy = st['x'] - sx, st['y'] - sy
                d = math.hypot(dx, dy)
                cand = dict(obstacle=i, type=kind, gait=st['gait'], dist=d,
                            along=math.cos(syaw) * dx + math.sin(syaw) * dy,
                            lateral=-math.sin(syaw) * dx + math.cos(syaw) * dy,
                            yaw_deg=wrap_deg(st['yaw_deg'] - math.degrees(syaw)))
                if best is None or d < best['dist']:
                    best = cand
                if abs(cand['yaw_deg']) <= 45.0 and d <= 1.0 and \
                        (best_yaw is None or d < best_yaw['dist']):
                    best_yaw = cand
        if best_yaw is not None:
            # the obstacle the dog was facing into (within 45 deg) wins over a nearer line-up spot
            # it was side-on to (3x5 tr268 H t2, tr225 C t2: a stairs crossing started 0.5 m out
            # was given to the pipe tile's spot at yaw -88)
            best = best_yaw
        if best is None or best['dist'] > 1.0:
            msg = (f'crossing started at ({st["x"]:.2f},{st["y"]:.2f}) in {st["gait"]}, '
                   'not at any obstacle')
            if st['gait'] == 'rug_general':
                # box tiles: rugged General is also the walking gait, so a crossing of a misread
                # tile changes nothing on the floor; a note (falls/collisions are scored anyway)
                details.setdefault('warnings', []).append(msg)
            else:
                problems.append(msg)
            continue
        details['stagings'].append(best)
        if best['type'] == 'stairs' and abs(best['yaw_deg']) > 45.0:
            # a crossing that started beside the stairs facing across them (yaw ~90 off: a box
            # tile next to them in rugged General) is not a stairs crossing (3x5 tr282 D t1 and
            # tr286 E t1 got stairs credit from yaw +90/+85 with no stairs crossing in the log)
            details.setdefault('warnings', []).append(
                f'crossing at ({st["x"]:.2f},{st["y"]:.2f}) next to the stairs, yaw '
                f'{best["yaw_deg"]:+.1f} deg off: not a stairs crossing')
            continue
        if best['obstacle'] in crossed:
            # a later crossing whose nearest line-up spot is an obstacle already crossed (e.g. the
            # far side of the stairs, then a box tile next to them in rugged General): not a re-cross
            continue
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
        # a curtain walked through on a route leg (no crossing of its own) is crossed too: the
        # dog is past the cloth (3x6 round 16 seed 101 ended 0.7 m beyond it, scored as missed)
        beyond = sum(1 for x, y in track
                     if 0.3 <= c * (x - fx) + sn * (y - fy) <= 1.0
                     and abs(-sn * (x - fx) + c * (y - fy)) < half)
        # one point is enough: the track is sampled every 0.2 m, so a dog that stops 0.3-0.5 m
        # past the cloth can leave a single point there (3x5 tr94 A t1: truth 0.68 m past, missed)
        if kind == 'curtain' and beyond >= 1:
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
        # out through the exit gap at any point: a dog that went through it and then walked on
        # along the outside (3x6 round 16 seed 105, ended 2 m to the side) did leave by it
        # since 2026-11-13 (TA): reaching the final cell is the finish; out through the
        # opening counts too
        through = report.get('final_cell_time') is not None or \
            any(in_final_cell(sc, x, y) for x, y in track) or \
            in_final_cell(sc, status.get('x', 0), status.get('y', 0)) or \
            any(y > top + 0.3 and abs(x - ex[0]) < info['cell'] for x, y in track)
        if not through:
            problems.append(f'did not reach the final cell (ended at '
                            f'({status.get("x", 0):.2f},{status.get("y", 0):.2f}))')
    # objectives (QR codes, scenes): the camera faced each one from close enough
    objs = sc.get('objectives', [])
    if objs:
        seen = scanned_objectives(sc, report)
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
        kind = arena_mod.near_obstacle(sc, d['x'], d['y'],
                                       prefer=lambda k, t=d['type']: right_type(k, t))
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
    if info.get('time_limit'):
        problems = challenge_summary(sc, report, problems, details)
    return not problems, problems, details


# Five-minute challenge (challenge_course.py): what counts is how much got done in the time.
# A miss (a terrain cell not crossed, a QR code not scanned, a spot off, a label, a wall hit) is
# points not scored; a run fails on a fall, missing the stairs or the curtain, or not getting
# out in time.
SOFT = ('was never crossed', 'never scanned', 'approach spot off', 'detected ',
        'false detections')


# booklet v5 points (2026-11-14, still TBC): terrain 5 per cell, stairs 20, curtain 15, the five
# scene missions M01-M05 (object 10, hazard 10, survivor 1 10, QR message 5, survivor 2 10) and
# 10 for stopping in the final cell. The old "room 10 each" and "survivor 10 each" are gone.
# The sim's rooms stand in for M01/M02 (a scan of the room the mission names), its survivors
# for M03/M05 and its QR code for M04. The drone and time bonuses are left out.
POINTS = {'terrain': 5, 'stairs': 20, 'curtain': 15, 'M01': 10, 'M02': 10, 'M03': 10,
          'M04': 5, 'M05': 10, 'final_stop': 10, 'collision': -10}


def course_missions(sc):
    """The course's M01-M05 (sc['missions']), or ones made up from its objectives for courses
    from before booklet v5: the first two rooms for M01/M02, the first two survivors, the first
    QR code. [(mission id, objective index)]."""
    objs = sc.get('objectives', [])
    if sc.get('missions'):
        return [(m['id'], m['objective']) for m in sc['missions']]
    rooms = [k for k, o in enumerate(objs) if o['type'].startswith('room_')]
    surv = [k for k, o in enumerate(objs) if o['type'] == 'survivor']
    qr = [k for k, o in enumerate(objs) if o['type'] == 'qr_code']
    out = list(zip(('M01', 'M02'), rooms)) + list(zip(('M03', 'M05'), surv))
    return out + [('M04', qr[0])] if qr else out


def challenge_summary(sc, report, problems, details):
    gts = arena_mod.gt_obstacles(sc)
    never = {q.split(' was never crossed')[0] for q in problems if 'was never crossed' in q}
    done = [k for i, k, _ in gts if f'{k} {i}' not in never]
    kinds = [k for _, k, _ in gts]
    status = report.get('status', {})
    out = 'did not reach the final cell' not in ' '.join(problems)
    objs = sc.get('objectives', [])
    scanned = set(scanned_objectives(sc, report))
    missions = course_missions(sc)
    m_done = [m for m, k in missions if k in scanned]
    hits = int(status.get('collisions') or 0)
    stop = bool(out and report.get('final_stop'))
    pts = {'terrain': POINTS['terrain'] * sum(1 for k in done if k not in ('stairs', 'curtain')),
           'stairs': POINTS['stairs'] * done.count('stairs'),
           'curtain': POINTS['curtain'] * done.count('curtain'),
           'missions': sum(POINTS[m] for m in m_done),
           'final_stop': POINTS['final_stop'] * stop,
           'collision': POINTS['collision'] * hits}
    best = (POINTS['terrain'] * sum(1 for k in kinds if k not in ('stairs', 'curtain'))
            + POINTS['stairs'] * kinds.count('stairs') + POINTS['curtain'] * kinds.count('curtain')
            + sum(POINTS[m] for m, _ in missions) + POINTS['final_stop'])
    total = sum(pts.values())
    details['challenge'] = (
        f'{total}/{best} points: {len(done)}/{len(gts)} obstacles crossed, '
        f'missions {"+".join(m_done) or "none"} ({len(m_done)}/{len(missions)}), '
        f'{len(scanned)}/{len(objs)} objectives, '
        f'stairs {"yes" if "stairs" in done else "no"}, '
        f'curtain {"yes" if "curtain" in done else "no"}'
        + ('' if 'stairs' in kinds else ' (no stairs)') +
        f', {hits} collision(s), final cell {"yes" if out else "no"}'
        f'{" and stopped" if stop else (" (not stopped)" if out else "")} in '
        f'{report.get("mission_time") or 0:.0f} s of {sc["arena_info"]["time_limit"]:.0f}')
    details['challenge_points'] = dict(total=total, best=best, parts=pts, crossed=len(done),
                                       obstacles=len(gts), objectives=len(scanned),
                                       missions=m_done, final_stop=stop,
                                       n_objectives=len(objs), out=out,
                                       mission_time=report.get('mission_time'))
    # caven 2026-11-10: the must-dos are the stairs, the curtain and getting out in time; a
    # collision costs points but doesn't fail the run; everything else is points
    hits_txt = 'collision(s) with walls or posts'
    details.setdefault('misses', []).extend(
        q for q in problems if any(k in q for k in SOFT) or hits_txt in q)
    hard = [q for q in problems if not any(k in q for k in SOFT) and hits_txt not in q]
    hard += [f'{k} not crossed' for k in ('stairs', 'curtain') if k in kinds and k not in done]
    if report.get('time_up'):
        hard.append(f'still in the course at {sc["arena_info"]["time_limit"]:.0f} s')
    return hard


def _walls(sc):
    return [(o['x1'], o['y1'], o['x2'], o['y2']) for o in sc['world'] if o['type'] == 'wall']


def _crosses(a, b, w):
    """Does segment a-b cross wall segment w (x1, y1, x2, y2)?"""
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    c, d = (w[0], w[1]), (w[2], w[3])
    return side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0


# seconds the dog must hold still facing an objective for it to count (2026-11-10, Lab 6):
# a QR code is decoded on the dog (OpenCV, a few steady frames); a scene needs a steady photo
# for the VLM server, whose answer (3-8 s, one query at a time per group) comes back while the
# dog walks on, plus the depth for the survivor's location
DWELL = {'qr_code': 3.0, 'survivor': 3.0}
DWELL_ROOM = 3.0          # room_<type>: a photo of the room, like a survivor scene


def scanned_objectives(sc, report, hold=2.9):
    """Indices of the objectives successfully scanned (caven 2026-11-12): the mission said it
    was sending the image of that item (/mission/scan "sending"), then "scanned" at least hold s
    later, and at both moments the dog's true pose had the item in the camera's view, square
    on, within 2 m, no wall in between. Holding still near one is not enough any more."""
    objs, walls = sc.get('objectives', []), _walls(sc)
    out = []
    for k, o in enumerate(objs):
        send = [e for e in report.get('scans', []) if e['id'] == k and e['event'] == 'sending']
        done = [e for e in report.get('scans', []) if e['id'] == k and e['event'] == 'scanned']
        if any(d['wall_t'] - s_['wall_t'] >= hold and
               objective_seen(o, [s_['pose']], walls, dwell=0.0) and
               objective_seen(o, [d['pose']], walls, dwell=0.0)
               for s_ in send for d in done if d['wall_t'] >= s_['wall_t']):
            out.append(k)
    return out


def objective_seen(o, views, walls, max_dist=2.0, half_fov=35.0, max_incidence=60.0,
                   dwell=None):
    """Did the camera (on the dog's nose, looking ahead) face objective o from within max_dist,
    with o inside half_fov of the view direction, o's face turned towards the dog, and no wall
    in between? views: [(x, y, yaw_deg)] or [(x, y, yaw_deg, t_from, t_to)]; with times, the
    dog must have held that view for `dwell` s (default DWELL for o's type)."""
    fy = math.radians(o.get('yaw_deg', 0.0))
    need = DWELL.get(o['type'], DWELL_ROOM if o['type'].startswith('room_') else 0.0) \
        if dwell is None else dwell
    for v in views:
        x, y, yaw = v[:3]
        if len(v) >= 5 and v[4] - v[3] < need:
            continue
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
    got = list(status.get('gait_log') or [])
    if expect and got[:1] == ['flat_slow'] and expect[:1] != ['flat_slow']:
        got = got[1:]                     # the walk gait, set before the first approach
    if expect and got != expect:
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


def scan_event(data, status, wall_t):
    """A /mission/scan message with the dog's true pose when it came."""
    e = json.loads(data)
    e['wall_t'] = wall_t
    e['pose'] = (status.get('x', 0.0), status.get('y', 0.0), status.get('yaw_deg', 0.0)) \
        if status else (0.0, 0.0, 0.0)
    return e


def run(scenario_path, gazebo=True, timeout=600, log_path=None, extra_args=(), time_limit=None):
    """Launch one scenario and record what happened. Needs a sourced workspace and rclpy."""
    import rclpy
    from lite3_obstacle_msgs.msg import ObstacleArray
    from std_msgs.msg import String

    report = {'stagings': [], 'detections': {}, 'status': {}, 'complete': False, 'track': [],
              'views': [], 'scans': []}
    started = not rclpy.ok()
    if started:
        rclpy.init()
    node = rclpy.create_node('practice_watcher')
    prev_state = ['']
    armed = [False]       # between APPROACH and the first crossing step
    try:
        with open(scenario_path) as f:
            sc_final = yaml.safe_load(f)
        if final_cell(sc_final) is None:
            sc_final = None
    except Exception:
        sc_final = None

    def on_status(m):
        report['status'] = json.loads(m.data)
        st, tr = report['status'], report['track']
        if sc_final is not None and t_mission[0] is not None and \
                report.get('final_cell_time') is None and in_final_cell(sc_final, st['x'], st['y']):
            # first time in the final cell. The run no longer ends here (caven 2026-11-15):
            # passing through it while exploring ended runs with a room beside it unscanned.
            # It ends on the mission's own stop (MISSION COMPLETE) or at the time limit
            report['final_cell_time'] = round(time.monotonic() - t_mission[0], 1)
        if not tr or math.hypot(st['x'] - tr[-1][0], st['y'] - tr[-1][1]) > 0.2:
            tr.append((st['x'], st['y']))
        # views with how long the dog held each one (a photo or a QR decode needs it still)
        vw, now = report['views'], time.monotonic()
        if not vw or math.hypot(st['x'] - vw[-1][0], st['y'] - vw[-1][1]) > 0.1 or \
                abs(wrap_deg(st['yaw_deg'] - vw[-1][2])) > 10.0:
            vw.append([st['x'], st['y'], st['yaw_deg'], now, now])
        else:
            vw[-1][4] = now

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

    t_mission = [None]

    def on_mission(m):
        report['mission_state'] = m.data
        if t_mission[0] is None and m.data.startswith('STEP:'):
            t_mission[0] = time.monotonic()
        if m.data in ('COMPLETE', 'FAILED') and t_mission[0] is not None and \
                'mission_time' not in report:
            report['mission_time'] = round(time.monotonic() - t_mission[0], 1)

    def on_scan(m):
        report['scans'].append(scan_event(m.data, report['status'], time.monotonic()))

    node.create_subscription(String, '/mission/scan', on_scan, 10)
    node.create_subscription(String, '/mission/state', on_mission, 10)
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
            if time_limit or sc_final is not None:
                # the challenge clock runs from the mission's first step; at the limit the run
                # is over, whatever the dog is doing, and in the final cell it is done
                while proc.poll() is None:
                    if time.monotonic() - t0 > timeout:
                        raise subprocess.TimeoutExpired(cmd, timeout)
                    if report.get('mission_state') in ('COMPLETE', 'FAILED'):
                        # the mission's own end: stopped in the final cell (+10) or given up
                        st = report.get('status') or {}
                        inside = bool(sc_final is not None and st and
                                      in_final_cell(sc_final, st.get('x', 0), st.get('y', 0)))
                        if inside:
                            wait_final_stop(report, sc_final, timeout=6.0)
                        if sc_final is not None:
                            # why a mission stop did or didn't score (3x5 tr307 H t2: stopped
                            # leaning on the exit-row tile, scored 'not stopped')
                            print(f"final stop check: mission {report.get('mission_state')}, "
                                  f"truth ({st.get('x', float('nan')):.2f},"
                                  f"{st.get('y', float('nan')):.2f}), final cell "
                                  f"{final_cell(sc_final)}, 0.3 m inside {inside}, "
                                  f"still 2 s {bool(report.get('final_stop'))}", flush=True)
                        break
                    if time_limit and t_mission[0] is not None and \
                            time.monotonic() - t_mission[0] > time_limit:
                        report['time_up'] = True
                        report['mission_time'] = float(time_limit)
                        break
                    time.sleep(0.5)
            else:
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
    ap.add_argument('--detector-clouds', default=os.environ.get(
        'LITE3_DETECTOR_CLOUDS', '/camera/depth/points,/livox/points'),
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
                  log_path=p.replace('.yaml', '.headless.log' if a.headless else '.gz.log'),
                  time_limit=sc.get('arena_info', {}).get('time_limit'))
        ok, problems, details = score(sc, rep)
        for s in details['stagings']:
            if s:
                print(f'  {s["type"]:12s} approach spot: along {s["along"]:+.3f} m  lateral '
                      f'{s["lateral"]:+.3f} m  yaw {s["yaw_deg"]:+.1f} deg  gait {s["gait"]}')
        for w in details.get('warnings', []):
            print(f'  note: {w}')
        for k in ('challenge', 'turning', 'objectives', 'coverage'):
            if k in details:
                print(f'  {k}: {details[k]}')
        for q in details.get('misses', []):
            print(f'  miss: {q}')
        print(f'  {"PASS" if ok else "FAIL"} in {rep["duration"]} s' +
              ''.join(f'\n  - {q}' for q in problems) + f'\n  log: {rep["log"]}', flush=True)
        results.append((p, ok))
    n_ok = sum(ok for _, ok in results)
    print(f'\n{n_ok}/{len(results)} layouts passed')
    return 0 if n_ok == len(results) else 1


if __name__ == '__main__':
    raise SystemExit(main())
