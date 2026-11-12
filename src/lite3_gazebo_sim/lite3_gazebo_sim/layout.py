"""Random obstacle layouts for challenge-day practice, and the ground truth to score runs against.

On challenge day the stairs and the triangles cell are moved to a new layout. A layout here is a normal
scenario file (same format as lite3_crossing_sim/config/scenario_*.yaml) with the obstacles at
random positions and headings inside an arena, a random start pose, random leg-odometry error and
a random crossing order. Nothing in it is given to the robot except the mission (which only says
which obstacle *type* to cross next): the dog has to find each obstacle and its entry itself.

A layout is valid when:
  * every obstacle and its approach/exit corridors (1.7 m long, 1.2 m wide, on both faces it can
    be crossed from) fit inside the arena and don't overlap another obstacle,
  * obstacles are at least 1.2 m apart (the dog needs room to walk between them),
  * the start pose is clear of everything,
  * each next obstacle is within 4.2 m of where the dog will be (so a stop-and-look spin can see it).

  ros2 run lite3_gazebo_sim random_layout --seed 7 --out /tmp/layout_7.yaml
  ros2 run lite3_gazebo_sim random_layout --count 20 --out-dir /tmp/layouts
"""

import argparse
import math
import os
import random

import yaml

from lite3_obstacle_crossing.names import DETECTED_AS, SIM_TERRAIN, thing_name

# Footprints in the obstacle frame (x = crossing direction from the entry face, y = left).
# Same sizes as World.add_stairs / add_terrain_*. Keys are thing names (docs/NAMING.md); the
# mission's cross steps name the detector type (cross_type).
SHAPES = {
    'stairs': dict(depth=0.50, width=0.90, entry_v=0.0, gaits=['rug_h_step', 'flat_slow']),
    'terrain_triangles': dict(depth=1.10, width=1.60, entry_v=0.385, gaits=['rug_general', 'flat_slow']),
    'terrain_troughs': dict(depth=1.10, width=1.10, entry_v=0.0, gaits=['rug_general', 'flat_slow']),
    'terrain_blocks': dict(depth=1.10, width=1.10, entry_v=0.0, gaits=['rug_h_step', 'flat_slow']),
    # the made-up cells (lite3_crossing_sim/terrain_cells.py): General or H-Step both walk them
    **{k: dict(depth=1.10, width=1.10, entry_v=0.0, gaits=['rug_general', 'flat_slow'])
       for k in SIM_TERRAIN},
}


def cross_type(thing):
    """The detector type a mission asks for to cross this thing (terrain_troughs -> terrain_cell)."""
    return DETECTED_AS.get(thing, (thing,))[0]
DEFAULT_ARENA = dict(xmin=-4.0, xmax=6.0, ymin=-4.0, ymax=4.0, height=0.6)
CORRIDOR_LEN, CORRIDOR_HALF_W = 1.7, 0.6
SEPARATION = 1.2
MAX_SEARCH_DIST = 4.2


def _to_world(o, u, v):
    yaw = math.radians(o['yaw_deg'])
    c, s = math.cos(yaw), math.sin(yaw)
    return o['x'] + c * u - s * v, o['y'] + s * u + c * v


def _to_local(o, x, y):
    yaw = math.radians(o['yaw_deg'])
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = x - o['x'], y - o['y']
    return c * dx + s * dy, -s * dx + c * dy


def gt_entries(o):
    """Ground-truth entry spots for an obstacle: [(x, y, yaw_rad)], one per face it can be
    crossed from (front and back: both obstacles are symmetric front-to-back)."""
    sh = SHAPES[thing_name(o)]
    yaw = math.radians(o['yaw_deg'])
    fx, fy = _to_world(o, 0.0, sh['entry_v'])
    bx, by = _to_world(o, sh['depth'], sh['entry_v'])
    return [(fx, fy, yaw), (bx, by, math.atan2(math.sin(yaw + math.pi), math.cos(yaw + math.pi)))]


def staging_spot(entry, standoff):
    """Where the dog should stand to start crossing: `standoff` before the entry, facing in."""
    x, y, yaw = entry
    return x - standoff * math.cos(yaw), y - standoff * math.sin(yaw), yaw


def _rects(o, margin=0.0):
    """Footprint and corridor rectangles in the obstacle frame: (umin, umax, vmin, vmax)."""
    sh = SHAPES[thing_name(o)]
    d, hw, ev = sh['depth'], sh['width'] / 2, sh['entry_v']
    foot = (-margin, d + margin, -hw - margin, hw + margin)
    front = (-CORRIDOR_LEN, 0.0, ev - CORRIDOR_HALF_W, ev + CORRIDOR_HALF_W)
    back = (d, d + CORRIDOR_LEN, ev - CORRIDOR_HALF_W, ev + CORRIDOR_HALF_W)
    return foot, [front, back]


def _sample(o, rect, step=0.1):
    u0, u1, v0, v1 = rect
    nu, nv = max(2, int((u1 - u0) / step) + 1), max(2, int((v1 - v0) / step) + 1)
    for i in range(nu):
        for j in range(nv):
            yield _to_world(o, u0 + (u1 - u0) * i / (nu - 1), v0 + (v1 - v0) * j / (nv - 1))


def _inside(rect, u, v):
    return rect[0] <= u <= rect[1] and rect[2] <= v <= rect[3]


def _in_arena(arena, x, y, margin):
    return (arena['xmin'] + margin <= x <= arena['xmax'] - margin
            and arena['ymin'] + margin <= y <= arena['ymax'] - margin)


def in_footprint(o, x, y, margin=0.0):
    foot, _ = _rects(o, margin)
    return _inside(foot, *_to_local(o, x, y))


def check_layout(sc):
    """List of problems with a scenario (empty = valid)."""
    arena = sc.get('arena') or DEFAULT_ARENA
    obs = sc['world']
    problems = []
    for i, o in enumerate(obs):
        foot, corridors = _rects(o)
        if not all(_in_arena(arena, x, y, 0.15) for x, y in _sample(o, foot)):
            problems.append(f'{o["type"]} {i} sticks out of the arena')
        for c in corridors:
            if not all(_in_arena(arena, x, y, 0.25) for x, y in _sample(o, c)):
                problems.append(f'{o["type"]} {i} corridor leaves the arena')
            for k, other in enumerate(obs):
                if k != i and any(in_footprint(other, x, y, 0.3) for x, y in _sample(o, c)):
                    problems.append(f'{o["type"]} {i} corridor blocked by {other["type"]} {k}')
        for k, other in enumerate(obs):
            if k > i and any(in_footprint(other, x, y, SEPARATION / 2)
                             for x, y in _sample(o, _rects(o, SEPARATION / 2)[0])):
                problems.append(f'{o["type"]} {i} and {other["type"]} {k} are too close')
    sx, sy, _ = sc['start']
    if not _in_arena(arena, sx, sy, 0.6):
        problems.append('start outside the arena')
    if any(in_footprint(o, sx, sy, 0.9) for o in obs):
        problems.append('start too close to an obstacle')
    # each obstacle in mission order must be within search distance of where the dog will be
    order = [s['cross']['type'] for s in sc['mission']['steps'] if 'cross' in s]
    by_type = {cross_type(thing_name(o)): o for o in obs}
    here = [(sx, sy)]
    for t in order:
        o = by_type.get(t)
        if o is None:
            problems.append(f'mission crosses {t} but there is none')
            continue
        ents = gt_entries(o)
        if min(math.hypot(e[0] - h[0], e[1] - h[1]) for e in ents for h in here) > MAX_SEARCH_DIST:
            problems.append(f'{t} is out of sight range from the previous spot')
        # after crossing the dog is past either face
        sh = SHAPES[thing_name(o)]
        here = [_to_world(o, -0.6, sh['entry_v']), _to_world(o, sh['depth'] + 0.6, sh['entry_v'])]
    return problems


def generate(seed, types=('stairs', 'terrain_triangles'), arena=None, odom_error=(0.0, 0.05),
             max_tries=5000):
    """A random valid scenario dict. Same seed -> same layout."""
    rng = random.Random(seed)
    arena = dict(arena or DEFAULT_ARENA)
    for _ in range(max_tries):
        obs = [{'type': t, 'x': round(rng.uniform(arena['xmin'], arena['xmax']), 2),
                'y': round(rng.uniform(arena['ymin'], arena['ymax']), 2),
                'yaw_deg': round(rng.uniform(-180, 180), 1)} for t in types]
        order = list(types)
        rng.shuffle(order)
        sc = {
            'world': obs,
            'arena': arena,
            'start': [round(rng.uniform(arena['xmin'], arena['xmax']), 2),
                      round(rng.uniform(arena['ymin'], arena['ymax']), 2),
                      round(rng.uniform(-180, 180), 1)],
            'sim_params': {
                'odom_scale_error': round(rng.uniform(*odom_error), 3),
                'map_to_odom': [round(rng.uniform(-1, 1), 2), round(rng.uniform(-1, 1), 2),
                                round(rng.uniform(-20, 20), 1)],
            },
            'mission': {'on_fail': 'stop', 'steps': [{'auto_mode': True}] + [
                {'cross': {'type': cross_type(t), 'search_spin': True, 'timeout': 90}}
                for t in order]},
            'expect': {'gait_log': [g for t in order for g in SHAPES[t]['gaits']]},
            'layout_seed': seed,
        }
        if not check_layout(sc):
            return sc
    raise RuntimeError(f'no valid layout found for seed {seed} in {max_tries} tries')


def main(argv=None):
    ap = argparse.ArgumentParser(description='Random challenge-day obstacle layouts (scenario files).')
    ap.add_argument('--seed', type=int, default=None, help='layout seed (default: random)')
    ap.add_argument('--count', type=int, default=1, help='how many layouts (seed, seed+1, ...)')
    ap.add_argument('--out', default=None, help='output file (single layout)')
    ap.add_argument('--out-dir', default=None, help='output folder (layout_<seed>.yaml)')
    ap.add_argument('--types', nargs='+', default=['stairs', 'terrain_triangles'],
                    choices=list(SHAPES), help='obstacles (thing names, docs/NAMING.md)')
    a = ap.parse_args(argv)
    seed = a.seed if a.seed is not None else random.randrange(1_000_000)
    for k in range(a.count):
        sc = generate(seed + k, types=a.types)
        text = yaml.safe_dump(sc, sort_keys=False, default_flow_style=None)
        if a.out_dir:
            os.makedirs(a.out_dir, exist_ok=True)
            path = os.path.join(a.out_dir, f'layout_{seed + k}.yaml')
        elif a.out and a.count == 1:
            path = a.out
        else:
            print(f'# layout seed {seed + k}\n{text}')
            continue
        with open(path, 'w') as f:
            f.write(text)
        print(path)


if __name__ == '__main__':
    main()
