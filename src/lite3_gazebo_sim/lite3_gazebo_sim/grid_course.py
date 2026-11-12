"""Random courses built like the real one: a grid of modular cells side by side.

The lab sample layout and the booklet's Figure 1 are a grid of square OSB cells (about 1.2 m)
standing next to each other. A cell is plain floor, a terrain cell (troughs, triangles, blocks),
the stairs or a room. Neighbouring cells open straight into each other wherever a wall panel is
left out, so the floor is mostly open between cells, not a maze of corridors with doorways.

  * cols x rows cells of `cell` m (default 3 x 5 of 1.2 m), 60 cm walls round the outside, the
    start cell bottom-left with the dog facing up (+y), the exit a gap in the top wall above a
    random top cell (the Drone Launch Area beyond it),
  * terrain cells and the stairs on cells a random start -> exit route goes straight through,
    with wall panels along their sides,
  * the cells between two obstacles form an open zone with no walls inside it (`open_share` < 1
    puts some panels back); wall panels only where two zones meet, so each obstacle is the way
    from one zone into the next and every one has to be crossed,
  * no curtains (not delivered yet), rooms are just dead-end cells.

The block cell uses the heights measured on 2026-11-03 (about 14 cm, neighbours 2.5-10 cm apart,
with empty slots like the sample-layout bags): `heights: [0.10, 0.15]`, `empty: 0.3`.

  ros2 run lite3_gazebo_sim grid_course --seed 5 --out /tmp/grid_5.yaml
  ros2 run lite3_gazebo_sim practice --nav nav2 --scenario /tmp/grid_5.yaml
"""

import argparse
import math
import random

import yaml

from lite3_obstacle_crossing.names import SIM_TERRAIN

from .arena import DIRS, _centre, _path, _tree

WALL_H = 0.6
LAB_CELLS = ('terrain_troughs', 'terrain_triangles', 'terrain_blocks')
# measured about 14 cm (2026-11-03); the sample-layout bags read 10-16 cm. 15 cm top: at 16 cm the
# sim's H-Step limit (16 cm, a guess) made every tall block a coin toss
BLOCK_HEIGHTS = [0.10, 0.15]
# empty slots: the sample-layout bags show the floor between blocks (holes 0.29-0.38), which is
# what the detector tells blocks apart by; with none the cell stayed `unknown` (seed 3)
BLOCK_EMPTY = 0.3


def generate(seed, cols=3, rows=5, cell=1.2, n_terrain=3, stairs=True, open_share=1.0,
             terrain_kinds=LAB_CELLS, atrium=3.0, max_tries=4000, run_max=1):
    rng = random.Random(seed)
    for _ in range(max_tries):
        sc = _try(rng, cols, rows, cell, n_terrain, stairs, open_share, terrain_kinds, atrium,
                  run_max)
        if sc is not None:
            sc['layout_seed'] = seed
            return sc
    raise RuntimeError(f'no grid course for seed {seed}')


def tight(seed, **kw):
    """The tight course: 4 x 5 cells, 7 terrain cells drawn from the lab's three and the ten
    made-up ones (lite3_crossing_sim/terrain_cells.py), in runs of up to 3 back to back."""
    args = dict(cols=4, rows=5, n_terrain=7, terrain_kinds=LAB_CELLS + SIM_TERRAIN, run_max=3)
    args.update(kw)
    sc = generate(seed, **args)
    # mostly terrain: walk in H-Step between crossings, not the flat gait (4 cm edges). General
    # (12 cm) fell off 15 cm blocks Nav2 drove onto before they were typed (batch A, seed 1004).
    sc['mission']['steps'].insert(1, {'gait': 'rug_h_step'})
    sc['crossing_params'] = {'walk_gait': 'rug_h_step'}
    return sc


# Course sizes for the mixed set (caven, 2026-11-10: up to a 5 m x 6 m course of 30 cells):
# (cols, rows, cell size). The 30-cell one uses 1.0 m cells to fit 5 x 6 m; the terrain cells in
# it are 0.9 m.
SIZES = [(3, 4, 1.2), (4, 4, 1.2), (4, 5, 1.2), (5, 5, 1.0), (5, 6, 1.0)]
ALL_TERRAIN = LAB_CELLS + SIM_TERRAIN


def mixed(seed, size=None, **kw):
    """A course from the mixed set: size from SIZES (by seed unless given), terrain unique
    (every cell a different kind), repeated (one to three kinds over and over) or mixed, runs of
    up to 3 back to back, one stairs, and objectives (QR codes and scenes to scan) on the walls of
    the floor cells. Walks and crosses in H-Step like the tight course."""
    rng = random.Random(seed * 7919 + 1)
    cols, rows, cell = SIZES[seed % len(SIZES)] if size is None else size
    mode = rng.choice(['unique', 'repeated', 'mixed'])
    if mode == 'unique':
        kinds = list(ALL_TERRAIN)
    elif mode == 'repeated':
        kinds = rng.sample(ALL_TERRAIN, rng.randint(1, 3))
    else:
        kinds = list(ALL_TERRAIN) + rng.sample(ALL_TERRAIN, 3) * 2
    n_terrain = max(2, round(cols * rows * 0.22))
    args = dict(cols=cols, rows=rows, cell=cell, n_terrain=n_terrain, terrain_kinds=tuple(kinds),
                run_max=3)
    args.update(kw)
    sc = None
    for n in range(n_terrain, 1, -1):         # big courses with many runs don't always fit
        try:
            sc = generate(seed, **{**args, 'n_terrain': n})
            break
        except RuntimeError:
            continue
    if sc is None:
        raise RuntimeError(f'no mixed course for seed {seed}')
    sc['mission']['steps'].insert(1, {'gait': 'rug_h_step'})
    sc['crossing_params'] = {'walk_gait': 'rug_h_step'}
    n_obj = 1 + cols * rows // 10
    sc['objectives'] = place_objectives(sc, rng, n_qr=n_obj, n_scene=n_obj)
    sc['mission']['steps'][2]['explore'].update(timeout=900 + 60 * cols * rows, scan_walls=True)
    sc['arena_info']['terrain_mode'] = mode
    return sc


def _cell_of(o):
    """Grid cell (col, row) an obstacle stands in, from its entry face and depth."""
    yaw = math.radians(o.get('yaw_deg', 0.0))
    half = (0.5 if o['type'] == 'stairs' else o.get('depth', 1.1)) / 2
    return o['x'] + half * math.cos(yaw), o['y'] + half * math.sin(yaw)


def place_objectives(sc, rng, n_qr=2, n_scene=2):
    """QR codes and scenes on walls facing into floor and terrain cells (not the stairs,
    curtain, start or exit tiles): [{type: qr_code|survivor, x, y, yaw_deg}], the pose of the panel's face, yaw pointing
    out of the wall into the cell. The sim only renders them; the scorer checks the camera faced
    each one from close enough (no QR decoding in the sim)."""
    info = sc['arena_info']
    cols, rows, cell = info['cols'], info['rows'], info['cell']
    walls = [o for o in sc['world'] if o['type'] == 'wall']
    taken = set()
    for o in sc['world']:
        if o['type'] not in ('wall', 'floor_platform', 'curtain'):
            x, y = _cell_of(o)
            taken.add((int(x // cell), int(y // cell)))
    taken.add((0, 0))
    # caven, 2026-11-12: QR codes and survivors hang on the walls of flat and terrain cells,
    # never on (either face of) a wall of the stairs, curtain, start or exit tiles
    # (the curtain's x, y is the middle of its cell, not an entry face)
    banned = {(int(o['x'] // cell), int(o['y'] // cell))
              for o in sc['world'] if o['type'] == 'curtain'}
    for o in sc['world']:
        if o['type'] == 'stairs':
            x, y = _cell_of(o)
            banned.add((int(x // cell), int(y // cell)))
    sx, sy = sc.get('start', (0.5, 0.5))[:2]
    banned.add((int(sx // cell), int(sy // cell)))
    if info.get('exit'):
        ex, ey = info['exit'][:2]
        banned.add((min(max(int(ex // cell), 0), cols - 1), min(max(int(ey // cell), 0), rows - 1)))
    terrain = {c for c in taken if c not in banned}

    def walled(c, d):
        x0, y0 = c[0] * cell, c[1] * cell
        if d[0]:                                  # a vertical side at x
            x = x0 + (cell if d[0] > 0 else 0.0)
            return any(abs(w['x1'] - x) < 1e-3 and abs(w['x2'] - x) < 1e-3
                       and min(w['y1'], w['y2']) <= y0 + 0.05
                       and max(w['y1'], w['y2']) >= y0 + cell - 0.05 for w in walls)
        y = y0 + (cell if d[1] > 0 else 0.0)
        return any(abs(w['y1'] - y) < 1e-3 and abs(w['y2'] - y) < 1e-3
                   and min(w['x1'], w['x2']) <= x0 + 0.05
                   and max(w['x1'], w['x2']) >= x0 + cell - 0.05 for w in walls)

    # floor cells the dog can walk to without stepping sideways off a terrain cell: the route's
    # floor cells and what opens off them (mixed course 26 hid a survivor in a dead end opening
    # off the side of a ramp cell)
    route = [tuple(c) for c in info.get('route', [])]
    reach = {c for c in route if c not in taken} or {(0, 0)}
    todo = list(reach)
    while todo:
        c = todo.pop()
        for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            n = (c[0] + d[0], c[1] + d[1])
            if 0 <= n[0] < cols and 0 <= n[1] < rows and n not in taken and n not in reach \
                    and not walled(c, d):
                reach.add(n)
                todo.append(n)
    spots = []
    for cx in range(cols):
        for cy in range(rows):
            c = (cx, cy)
            # floor cells the dog reaches, and the terrain cells on the route or next to them
            ok = c in reach or (c in terrain and any(
                (cx + d[0], cy + d[1]) in reach for d in ((1, 0), (-1, 0), (0, 1), (0, -1))))
            if c in banned or not ok:
                continue
            for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                # nor on the neighbouring cell's face of a banned tile's wall
                if walled(c, d) and (cx + d[0], cy + d[1]) not in banned:
                    spots.append(((cx, cy), d))
    rng.shuffle(spots)
    # one panel per cell while there are cells to spare; on crowded courses (few floor cells)
    # a second wall of the same cell
    out, used, used_sides = [], set(), set()
    for kind in ['qr_code'] * n_qr + ['survivor'] * n_scene:
        free = [s for s in spots if s[0] not in used] or [s for s in spots if s not in used_sides]
        for c, d in free:
            used.add(c)
            used_sides.add((c, d))
            ccx, ccy = (c[0] + 0.5) * cell, (c[1] + 0.5) * cell
            off = cell / 2 - 0.035                # on the wall face (walls are 5 cm thick)
            out.append({'type': kind, 'x': round(ccx + d[0] * off, 3),
                        'y': round(ccy + d[1] * off, 3),
                        'yaw_deg': round(math.degrees(math.atan2(-d[1], -d[0])), 1)})
            break
    return out


def _runs(rng, route, steps, straight, sizes):
    """Pick runs of consecutive straight route cells, one per size, with at least one free
    cell between runs (room to line up). Returns [[k, ...], ...] or None."""
    ok = set(straight)
    taken = set()
    out = []
    for size in sizes:
        starts = [k for k in straight
                  if all(k + i in ok and steps[k + i] == steps[k] for i in range(size))
                  and not any(k + i in taken for i in range(-1, size + 1))]
        if not starts:
            return None
        k = rng.choice(starts)
        out.append(list(range(k, k + size)))
        taken.update(range(k, k + size))
    return out


def _try(rng, cols, rows, cell, n_terrain, stairs, open_share, terrain_kinds, atrium,
         run_max=1):
    tree = _tree(cols, rows, rng)
    start = (0, 0)
    exit_cell = (rng.randrange(cols), rows - 1)
    route = _path(tree, start, exit_cell)
    steps = [(route[k + 1][0] - route[k][0], route[k + 1][1] - route[k][1])
             for k in range(len(route) - 1)] + [(0, 1)]
    # obstacle cells: the route goes straight through them; not the start or exit cell. Terrain
    # comes in runs of 1..run_max cells back to back; the stairs stand alone. A free cell before
    # and after every run (room to line up and to step off).
    straight = [k for k in range(1, len(route) - 1) if steps[k - 1] == steps[k]]
    sizes = []
    left = n_terrain
    while left > 0:
        n = min(left, rng.randint(1, run_max))
        sizes.append(n)
        left -= n
    if stairs:
        sizes.append(1)
    rng.shuffle(sizes)
    runs = _runs(rng, route, steps, straight, sizes)
    if runs is None:
        return None
    picks = sorted(k for r in runs for k in r)
    stairs_run = None
    if stairs:
        singles = [r for r in runs if len(r) == 1]
        stairs_run = rng.choice(singles)[0]
    kinds_pool = list(terrain_kinds)
    rng.shuffle(kinds_pool)
    kinds = []
    ti = 0
    for k in picks:
        if k == stairs_run:
            kinds.append('stairs')
        else:
            kinds.append(kinds_pool[ti % len(kinds_pool)])
            ti += 1
    obstacle_cells = {route[k]: (k, kind) for k, kind in zip(picks, kinds)}

    # Open floor: the cells between two obstacles on the route (and the side cells hanging off
    # them in the tree) form one zone, and every edge inside a zone is open. Walls go only where
    # two zones meet, so each obstacle is the way from one zone to the next. An obstacle cell
    # opens only to the route cells before and after it.
    for oc, (k, _) in obstacle_cells.items():
        d = steps[k]
        for e in tree:
            if oc in e:
                n = next(iter(e - {oc}))
                if (n[0] - oc[0]) * d[0] + (n[1] - oc[1]) * d[1] == 0:
                    return None      # the tree goes in through a side of the obstacle cell
    adj = {}
    for e in tree:
        p, q = tuple(e)
        adj.setdefault(p, []).append(q)
        adj.setdefault(q, []).append(p)
    zone = {}
    z = 0
    for k, c in enumerate(route):
        if c in obstacle_cells:
            z += 1
            zone[c] = ('obstacle', k)
        else:
            zone[c] = z
    todo = [c for c in route if c not in obstacle_cells]
    while todo:                      # side branches take the zone of the route cell they hang off
        c = todo.pop()
        for n in adj.get(c, []):
            if n not in zone:
                zone[n] = zone[c]
                todo.append(n)
    if len(zone) != cols * rows:
        return None
    open_edges = set()
    for cx in range(cols):
        for cy in range(rows):
            for d in ((1, 0), (0, 1)):
                c, n = (cx, cy), (cx + d[0], cy + d[1])
                if n[0] >= cols or n[1] >= rows:
                    continue
                e = frozenset((c, n))
                if c in obstacle_cells or n in obstacle_cells:
                    if e in tree and e <= set(route):
                        i, j = route.index(c), route.index(n)
                        if abs(i - j) == 1:
                            open_edges.add(e)
                elif zone[c] == zone[n] and (e in tree or rng.random() < open_share):
                    open_edges.add(e)

    world = []
    w = lambda x1, y1, x2, y2: world.append(  # noqa: E731
        {'type': 'wall', 'x1': round(x1, 3), 'y1': round(y1, 3), 'x2': round(x2, 3),
         'y2': round(y2, 3), 'height': WALL_H})
    W, H = cols * cell, rows * cell
    w(0, 0, W, 0)
    w(0, 0, 0, H)
    w(W, 0, W, H)
    ex0 = exit_cell[0] * cell
    if ex0 > 0:
        w(0, H, ex0, H)
    if ex0 + cell < W:
        w(ex0 + cell, H, W, H)
    if atrium > 0:
        a = atrium
        w(-a, -a, W + a, -a)
        w(-a, H + a, W + a, H + a)
        w(-a, -a, -a, H + a)
        w(W + a, -a, W + a, H + a)
    for cx in range(cols):
        for cy in range(rows):
            for d in ((1, 0), (0, 1)):
                n = (cx + d[0], cy + d[1])
                if n[0] >= cols or n[1] >= rows:
                    continue
                if frozenset(((cx, cy), n)) in open_edges:
                    continue
                if d == (1, 0):
                    w((cx + 1) * cell, cy * cell, (cx + 1) * cell, (cy + 1) * cell)
                else:
                    w(cx * cell, (cy + 1) * cell, (cx + 1) * cell, (cy + 1) * cell)

    width = round(cell - 0.1, 2)          # the cell's own floor, inside its neighbours' walls
    depth = round(min(1.1, cell - 0.1), 2)
    for c, (k, kind) in obstacle_cells.items():
        yaw_deg = DIRS[steps[k]]
        yaw = math.radians(yaw_deg)
        ux, uy = math.cos(yaw), math.sin(yaw)
        cx, cy = _centre(c, cell)
        half = (0.50 if kind == 'stairs' else depth) / 2
        fx, fy = cx - half * ux, cy - half * uy
        o = {'type': kind, 'x': round(fx, 3), 'y': round(fy, 3), 'yaw_deg': yaw_deg}
        if kind != 'stairs':
            o.update(width=width, depth=depth)
        if kind == 'terrain_blocks':
            o.update(seed=rng.randrange(1000), heights=BLOCK_HEIGHTS, empty=BLOCK_EMPTY)
        elif kind in SIM_TERRAIN:
            o.update(seed=rng.randrange(1000))
        world.append(o)
        if kind == 'stairs':
            # panels from the handrail posts to the cell sides: the stairs are the only way on
            vx, vy = -uy, ux
            px, py = fx + 0.25 * ux, fy + 0.25 * uy
            for sgn in (1.0, -1.0):
                w(px + sgn * 0.47 * vx, py + sgn * 0.47 * vy,
                  px + sgn * cell / 2 * vx, py + sgn * cell / 2 * vy)

    sx, sy = _centre(start, cell)
    start_yaw = 90.0
    c, s = math.cos(math.radians(start_yaw)), math.sin(math.radians(start_yaw))
    loc = [(c * (x - sx) + s * (y - sy), -s * (x - sx) + c * (y - sy))
           for x, y in ((0, 0), (W, 0), (0, H), (W, H))]
    bounds = [round(min(p[0] for p in loc), 2), round(max(p[0] for p in loc), 2),
              round(min(p[1] for p in loc), 2), round(max(p[1] for p in loc), 2)]
    return {
        'world': world,
        'start': [round(sx, 2), round(sy, 2), start_yaw],
        'sim_params': {'odom_scale_error': round(rng.uniform(0.0, 0.04), 3),
                       'map_to_odom': [0.0, 0.0, 0.0]},
        'mission': {'on_fail': 'stop', 'steps': [
            {'auto_mode': True},
            {'explore': {'bounds': bounds, 'timeout': 1500}},
            {'exit': {'timeout': 120}}]},
        'arena_info': {'cols': cols, 'rows': rows, 'cell': cell,
                       'exit': [round(ex0 + cell / 2, 2), round(H + 1.5, 2)],
                       'route': [list(r) for r in route]},
        'expect': {'arena': True},
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--seed', type=int, default=None)
    ap.add_argument('--out', default=None)
    ap.add_argument('--cols', type=int, default=3)
    ap.add_argument('--rows', type=int, default=5)
    ap.add_argument('--cell', type=float, default=1.2)
    ap.add_argument('--terrain', type=int, default=3)
    ap.add_argument('--tight', action='store_true',
                    help='4 x 5 cells, 7 terrain cells incl. the made-up ones, runs of up to 3')
    ap.add_argument('--mixed', action='store_true',
                    help='the mixed set: size by seed up to 5 x 6 cells, unique/repeated terrain, '
                         'one stairs, QR codes and scenes on the walls')
    ap.add_argument('--open-share', type=float, default=1.0,
                    help='share of the edges inside a zone left open (1 = open floor)')
    a = ap.parse_args(argv)
    seed = a.seed if a.seed is not None else random.randrange(100000)
    if a.mixed:
        sc = mixed(seed)
    elif a.tight:
        sc = tight(seed)
    else:
        sc = generate(seed, a.cols, a.rows, a.cell, a.terrain, open_share=a.open_share)
    text = yaml.safe_dump(sc, sort_keys=False, default_flow_style=None)
    if a.out:
        with open(a.out, 'w') as f:
            f.write(text)
        print(f'wrote {a.out} (seed {seed})')
    else:
        print(text)


if __name__ == '__main__':
    main()
