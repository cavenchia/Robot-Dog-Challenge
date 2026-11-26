"""Five-minute challenge courses (caven, 2026-11-10).

  * 5 x 6 cells of 1.0 m (a 5 m x 6 m maze, 30 cells), walls on the edges the maze tree leaves
    out (a few extra openings between floor cells), start bottom-left facing up, the exit a gap
    in the top wall,
  * about 20 obstacles: terrain cells (the lab's three and the ten made-up ones, mixed), one
    stairs and one curtain. Terrain stands anywhere, 90 deg turn cells included (caven
    2026-11-11); the stairs and the curtain on cells the route goes straight through,
  * every cell without an obstacle is a flat wooden platform 10 cm high (the course base,
    measured 2026-11-03), so there is little height change between cells; the cells before and
    after the stairs are always flat, and so is the curtain cell (its bar is about 90 cm up),
  * QR codes and survivor scenes on the walls of floor cells,
  * 5 minutes: `arena_info.time_limit` (the scorer stops counting there) and the mission's
    `time_limit` (the dog heads out in time).

  ros2 run lite3_gazebo_sim challenge_course --seed 5 --out /tmp/challenge_5.yaml
  ros2 run lite3_gazebo_sim practice --nav nav2 --scenario /tmp/challenge_5.yaml
"""

import argparse
import math
import random

import yaml

from .arena import DIRS, _centre, _path
from .grid_course import ALL_TERRAIN, BLOCK_EMPTY, BLOCK_HEIGHTS, WALL_H, place_objectives

from lite3_obstacle_crossing.names import SIM_TERRAIN

PLATFORM_H = 0.10          # course base above the floor, measured 2026-11-03
TIME_LIMIT = 300.0         # s, caven 2026-11-10
CURTAIN_TOP = 0.90         # upper bar above the ground (caven, 2026-11-10)
CURTAIN_BOTTOM = 0.30      # 20 cm above the cell floor: from the cell edge (LiDAR ~0.6 m off) it sees ~half a tile past the cloth (caven, 2026-11-12; 14 cm fell below what the detector can tell from a step)


def challenge(seed, cols=5, rows=6, cell=1.0, n_obstacles=20, open_share=0.25, tries=400,
              grid=False, turns=True):
    rng = random.Random(seed * 104729 + 3)
    best = None
    for _ in range(tries):
        sc = _try(rng, cols, rows, cell, n_obstacles, open_share, grid, turns)
        if sc is None:
            continue
        n = sum(1 for o in sc['world'] if o['type'] not in ('wall', 'floor_platform'))
        if best is None or n > best[0]:
            best = (n, sc)
        if n >= n_obstacles:
            break
    if best is None:
        raise RuntimeError(f'no challenge course for seed {seed}')
    sc = best[1]
    sc['layout_seed'] = seed
    return sc


def _straight_tree(cols, rows, rng, keep=0.65):
    """Random spanning tree (randomised DFS) that carries on straight with probability `keep`:
    long straight corridors, so there are cells an obstacle can stand in (one you cross in a
    straight line)."""
    seen = {(0, 0)}
    stack = [((0, 0), None)]
    edges = set()
    while stack:
        c, last = stack[-1]
        nbrs = [d for d in DIRS if 0 <= c[0] + d[0] < cols and 0 <= c[1] + d[1] < rows
                and (c[0] + d[0], c[1] + d[1]) not in seen]
        if not nbrs:
            stack.pop()
            continue
        d = last if last in nbrs and rng.random() < keep else rng.choice(nbrs)
        n = (c[0] + d[0], c[1] + d[1])
        edges.add(frozenset((c, n)))
        seen.add(n)
        stack.append((n, d))
    return edges


def _try(rng, cols, rows, cell, n_obstacles, open_share, grid=False, turns=True):
    tree = _straight_tree(cols, rows, rng)
    adj = {}
    for e in tree:
        p, q = tuple(e)
        adj.setdefault(p, []).append(q)
        adj.setdefault(q, []).append(p)
    start = (0, 0)
    exit_cell = (rng.randrange(cols), rows - 1)
    route = _path(tree, start, exit_cell)
    if len(route) < max(6, (cols * rows) // 3):
        return None
    # parent of every cell, from the start: an obstacle is crossed parent -> child first
    parent = {start: None}
    todo = [start]
    while todo:
        c = todo.pop(0)
        for n in adj.get(c, []):
            if n not in parent:
                parent[n] = c
                todo.append(n)

    def straight(c):
        nb = adj.get(c, [])
        if len(nb) != 2:
            return False
        (a, b) = nb
        return a[0] + b[0] == 2 * c[0] and a[1] + b[1] == 2 * c[1]

    def heading(c):
        p = parent[c]
        return (c[0] - p[0], c[1] - p[1])

    on_route = set(route)
    cand = [c for c in parent if c not in (start, exit_cell) and straight(c)]
    extra_open = set()
    if grid:
        # cells side by side like the real course (caven 2026-11-11: 4x5, 70% obstacles): any
        # cell with a cell straight ahead of its way in can hold terrain; that side is opened
        # so it is crossed in a straight line, not turned on
        def ahead(c):
            h = heading(c)
            n = (c[0] + h[0], c[1] + h[1])
            return n if 0 <= n[0] < cols and 0 <= n[1] < rows and n != start else None
        grid_cand = [c for c in parent if c not in (start, exit_cell) and c not in cand
                     and c not in on_route   # the way out stays straight through
                     and ahead(c) is not None]
    route_cand = [c for c in route if c in cand]
    if len(route_cand) < 3:
        return None
    stairs = rng.choice(route_cand)
    k = route.index(stairs)
    flat = {route[k - 1], route[k + 1], start, exit_cell}
    # not straight after the start: the dog sees the cloth first from a cell away
    curtain_opts = [c for c in route_cand if c != stairs and c not in flat and route.index(c) >= 2]
    if not curtain_opts:
        return None
    curtain = rng.choice(curtain_opts)
    flat.add(curtain)
    rest = [c for c in cand if c not in flat and c != stairs]
    if turns:
        # terrain in the 90 deg turns too (caven 2026-11-11): only the start, the exit, the
        # cells either side of the stairs (and the curtain's cell) are always flat
        rest += [c for c in parent if c not in cand and c not in (start, exit_cell)
                 and c not in flat and c != stairs]
    elif grid:
        more = [c for c in grid_cand if c not in flat and c != stairs]
        rng.shuffle(more)
        rest_n = max(0, n_obstacles - 1)
        rng.shuffle(rest)
        rest = rest + more[:max(0, rest_n - len(rest))]
    rng.shuffle(rest)
    # the route first, so the way out is never short of crossings; side branches after
    rest.sort(key=lambda c: c not in on_route)
    terrain = rest[:max(0, n_obstacles - 2)]     # n_obstacles counts the stairs and the curtain
    kinds = list(ALL_TERRAIN)
    rng.shuffle(kinds)
    obstacle = {stairs: 'stairs'}
    for i, c in enumerate(terrain):
        obstacle[c] = kinds[i % len(kinds)] if i < len(kinds) else rng.choice(ALL_TERRAIN)
        if grid and not straight(c):
            extra_open.add(frozenset((c, ahead(c))))
    # triangles and blocks stand in turn cells too: caven 2026-11-11, only the stairs and the
    # curtain are always straight through on the real course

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
    a = 3.0                               # the hall round the course
    w(-a, -a, W + a, -a)
    w(-a, H + a, W + a, H + a)
    w(-a, -a, -a, H + a)
    w(W + a, -a, W + a, H + a)
    for cx in range(cols):
        for cy in range(rows):
            for d in ((1, 0), (0, 1)):
                c, n = (cx, cy), (cx + d[0], cy + d[1])
                if n[0] >= cols or n[1] >= rows:
                    continue
                e = frozenset((c, n))
                if e in tree or e in extra_open:
                    continue
                if c not in obstacle and n not in obstacle and c != curtain and \
                        n != curtain and rng.random() < open_share:
                    continue                  # an extra opening between two floor cells
                if d == (1, 0):
                    w((cx + 1) * cell, cy * cell, (cx + 1) * cell, (cy + 1) * cell)
                else:
                    w(cx * cell, (cy + 1) * cell, (cx + 1) * cell, (cy + 1) * cell)

    width = round(cell - 0.1, 2)
    depth = round(cell, 2)                # flush with the platforms: no slot between cells
    for c in sorted(parent):
        cx, cy = _centre(c, cell)
        kind = obstacle.get(c)
        if kind is None:
            world.append({'type': 'floor_platform', 'x': round(cx, 3), 'y': round(cy, 3),
                          'size': cell, 'height': PLATFORM_H})
            continue
        st = heading(c)
        yaw_deg = DIRS[st]
        ux, uy = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
        half = (0.50 if kind == 'stairs' else depth) / 2
        fx, fy = cx - half * ux, cy - half * uy
        o = {'type': kind, 'x': round(fx, 3), 'y': round(fy, 3), 'yaw_deg': yaw_deg}
        if kind != 'stairs':
            o.update(width=width, depth=depth)
            # the way on to the side (a cell in a turn, or a branch): no side wall there
            # (round 20: the cells' 45 cm side walls closed every turn cell off)
            left = (-st[1], st[0])
            nbrs = list(adj.get(c, [])) + [n for e in extra_open if c in e for n in e if n is not None and n != c]
            sides = sorted({'left' if (n[0] - c[0], n[1] - c[1]) == left else 'right'
                            for n in nbrs if (n[0] - c[0], n[1] - c[1]) in
                            (left, (-left[0], -left[1]))})
            if sides:
                o['open_sides'] = sides
        if kind == 'terrain_blocks':
            o.update(seed=rng.randrange(1000), heights=BLOCK_HEIGHTS, empty=BLOCK_EMPTY)
        elif kind in SIM_TERRAIN:
            o.update(seed=rng.randrange(1000))
        world.append(o)
        if kind == 'stairs':
            vx, vy = -uy, ux
            px, py = fx + 0.25 * ux, fy + 0.25 * uy
            for sgn in (1.0, -1.0):
                w(px + sgn * 0.47 * vx, py + sgn * 0.47 * vy,
                  px + sgn * cell / 2 * vx, py + sgn * cell / 2 * vy)
    # the curtain hangs across the middle of its (flat) cell, along the route
    k = route.index(curtain)
    d = (route[k + 1][0] - curtain[0], route[k + 1][1] - curtain[1])
    cx, cy = _centre(curtain, cell)
    world.append({'type': 'curtain', 'x': round(cx, 3), 'y': round(cy, 3), 'yaw_deg': DIRS[d],
                  'gap': round(cell - 0.08, 2), 'top': CURTAIN_TOP, 'bottom': CURTAIN_BOTTOM})

    sx, sy = _centre(start, cell)
    start_yaw = 90.0
    c_, s_ = math.cos(math.radians(start_yaw)), math.sin(math.radians(start_yaw))
    loc = [(c_ * (x - sx) + s_ * (y - sy), -s_ * (x - sx) + c_ * (y - sy))
           for x, y in ((0, 0), (W, 0), (0, H), (W, H))]
    bounds = [round(min(p[0] for p in loc), 2), round(max(p[0] for p in loc), 2),
              round(min(p[1] for p in loc), 2), round(max(p[1] for p in loc), 2)]
    sc = {
        'world': world,
        'start': [round(sx, 2), round(sy, 2), start_yaw],
        'sim_params': {'odom_scale_error': round(rng.uniform(0.0, 0.04), 3),
                       'map_to_odom': [0.0, 0.0, 0.0]},
        'mission': {'on_fail': 'stop', 'time_limit': TIME_LIMIT, 'steps': [
            {'auto_mode': True},
            {'gait': 'rug_h_step'},
            {'explore': {'bounds': bounds, 'timeout': TIME_LIMIT, 'scan_walls': True,
                         'depth_first': True}},
            {'exit': {'timeout': 120}}]},
        'crossing_params': {'walk_gait': 'rug_h_step'},
        'arena_info': {'cols': cols, 'rows': rows, 'cell': cell,
                       'exit': [round(ex0 + cell / 2, 2), round(H + 1.5, 2)],
                       'route': [list(r) for r in route], 'time_limit': TIME_LIMIT,
                       'terrain_mode': 'challenge'},
        'expect': {'arena': True},
    }
    sc['objectives'] = place_objectives(sc, rng, n_qr=3, n_scene=3)
    return sc


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--seed', type=int, default=None)
    ap.add_argument('--out', default=None)
    ap.add_argument('--cols', type=int, default=5)
    ap.add_argument('--rows', type=int, default=6)
    ap.add_argument('--obstacles', type=int, default=None,
                    help='default: two thirds of the cells (20 in 5x6, 12 in 3x6)')
    ap.add_argument('--straight-only', action='store_true',
                    help='terrain only on straight runs (the rule before 2026-11-11)')
    ap.add_argument('--grid', action='store_true',
                    help='cells side by side (terrain also off the straight runs), for dense '
                         'courses: 4x5 with 14 obstacles')
    ap.add_argument('--shortcut', action='store_true',
                    help='curtain-shortcut course (caven 2026-11-11, the rule for new seeds): '
                         'the way out is 60-80 %% of the cells without the curtain, 30-50 %% '
                         'through it, the stairs near the end of both (shortcut_course.py)')
    ap.add_argument('--rooms', default='4-6',
                    help='with --shortcut: N or LO-HI scene rooms (rooms.py), each in a dead-end '
                         'cell, scanned for room points; QR codes and survivors hang on their '
                         'side walls (caven 2026-11-13, default 4-6; 0 = the courses before the '
                         'rooms)')
    ap.add_argument('--real', action='store_true',
                    help='a course like the real test mazes (caven 2026-11-22, real_course.py): '
                         '3x5, exit in the far wall, tiles a 20 cm step up, the pipe, a tile '
                         'behind the curtain')
    ap.add_argument('--trial', type=int, default=None,
                    help='with --real: test maze 1 or 2, drawn from the photos')
    ap.add_argument('--final-outside', action='store_true',
                    help='with --trial: the final cell is a walled cell outside the exit gap '
                         '(the real course, caven 26 Nov); run with LITE3_FINAL_OUTSIDE=true')
    a = ap.parse_args(argv)
    seed = a.seed if a.seed is not None else random.randrange(100000)
    n = a.obstacles if a.obstacles is not None else round(a.cols * a.rows * 2 / 3)
    if a.real:
        from .real_course import real_course, trial_course
        if a.trial:
            seed = 900 + a.trial
            sc = trial_course(a.trial, final_outside=a.final_outside)
        else:
            sc = real_course(seed)
    elif a.shortcut:
        from .shortcut_course import shortcut_course
        sc = shortcut_course(seed, cols=a.cols, rows=a.rows,
                             n_obstacles=a.obstacles if a.obstacles is not None else 17,
                             rooms=(tuple(int(v) for v in a.rooms.split('-'))
                                    if '-' in a.rooms else int(a.rooms)))
    else:
        sc = challenge(seed, cols=a.cols, rows=a.rows, n_obstacles=n, grid=a.grid,
                      open_share=0.5 if a.grid else 0.25, turns=not a.straight_only)
    text = yaml.safe_dump(sc, sort_keys=False, default_flow_style=None)
    if a.out:
        with open(a.out, 'w') as f:
            f.write(text)
        print(f'wrote {a.out} (seed {seed})')
    else:
        print(text)


if __name__ == '__main__':
    main()
