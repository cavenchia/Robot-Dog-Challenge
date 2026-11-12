"""Curtain-shortcut challenge courses (caven, 2026-11-11): the rule for every new-seed course.

  * cols x rows cells of 1 m (4 x 6 by default), walls wherever the maze leaves no way through,
  * the curtain hangs in a flat cell on a shortcut: the way out WITHOUT the curtain runs through
    60-80 % of the cells, the way out THROUGH the curtain through 30-50 %,
  * the stairs stand near the end of both ways out (one of the last four cells, crossed straight,
    flat cells either side, walls beside them), so every way out climbs them,
  * the other cells: terrain (n_obstacles counts the stairs and the curtain), flat platforms,
    dead ends; QR codes and survivor scenes on the walls of floor cells; 5 minutes.

The maze is a spanning tree of every cell except the curtain's, and the curtain cell joins two
cells of it in a straight line: one loop, and the curtain is the short side of it.

  ros2 run lite3_gazebo_sim challenge_course --shortcut --seed 500 --out /tmp/c500.yaml
"""

import math
import random

from .arena import DIRS, _centre
from .grid_course import ALL_TERRAIN, BLOCK_EMPTY, BLOCK_HEIGHTS, WALL_H, place_objectives
from .rooms import ROOM_TYPES

from lite3_obstacle_crossing.names import SIM_TERRAIN

PLATFORM_H = 0.10
TIME_LIMIT = 300.0
CURTAIN_TOP = 0.90
CURTAIN_BOTTOM = 0.30      # see challenge_course.py (caven, 2026-11-12)
D4 = ((1, 0), (-1, 0), (0, 1), (0, -1))


def _tree(rng, nodes, root, keep):
    seen = {root}
    stack = [(root, None)]
    edges = set()
    while stack:
        c, last = stack[-1]
        nb = [d for d in D4 if (c[0] + d[0], c[1] + d[1]) in nodes
              and (c[0] + d[0], c[1] + d[1]) not in seen]
        if not nb:
            stack.pop()
            continue
        d = last if last in nb and rng.random() < keep else rng.choice(nb)
        n = (c[0] + d[0], c[1] + d[1])
        edges.add(frozenset((c, n)))
        seen.add(n)
        stack.append((n, d))
    return edges if len(seen) == len(nodes) else None


def _adj(edges):
    adj = {}
    for e in edges:
        p, q = tuple(e)
        adj.setdefault(p, []).append(q)
        adj.setdefault(q, []).append(p)
    return adj


def _bfs(adj, a, b):
    prev = {a: None}
    todo = [a]
    while todo:
        c = todo.pop(0)
        for n in sorted(adj.get(c, [])):
            if n not in prev:
                prev[n] = c
                todo.append(n)
    if b not in prev:
        return None
    p = [b]
    while prev[p[-1]] is not None:
        p.append(prev[p[-1]])
    return p[::-1]


def _straight(p, i):
    a, c, b = p[i - 1], p[i], p[i + 1]
    return a[0] + b[0] == 2 * c[0] and a[1] + b[1] == 2 * c[1]


def layout(rng, cols=4, rows=6, long_share=(0.6, 0.8), short_share=(0.3, 0.5), tries=50000,
           dead_ends=0):
    """Maze edges with the curtain cell joined in, plus the two ways out. Returns a dict or
    raises. dead_ends > 0: also needs that many dead-end cells (one open side) free for scene
    rooms ('rooms' in the dict, in the order found)."""
    n = cols * rows
    lo_l, hi_l = math.ceil(long_share[0] * n), math.floor(long_share[1] * n)
    lo_s, hi_s = math.ceil(short_share[0] * n), math.floor(short_share[1] * n)
    cells = [(x, y) for x in range(cols) for y in range(rows)]
    start = (0, 0)
    for _ in range(tries):
        exit_cell = (rng.randrange(cols), rows - 1)
        cur = rng.choice([c for c in cells if c not in (start, exit_cell)])
        ax = rng.choice(((1, 0), (0, 1)))
        n1, n2 = (cur[0] - ax[0], cur[1] - ax[1]), (cur[0] + ax[0], cur[1] + ax[1])
        if not all(0 <= c[0] < cols and 0 <= c[1] < rows for c in (n1, n2)) or start in (n1, n2):
            continue
        tree = _tree(rng, set(cells) - {cur}, start, rng.choice((0.4, 0.6, 0.8)))
        if tree is None:
            continue
        edges = tree | {frozenset((cur, n1)), frozenset((cur, n2))}
        adj = _adj(edges)
        long_ = _bfs(_adj(tree), start, exit_cell)
        short = _bfs(adj, start, exit_cell)
        if cur not in short or not (lo_l <= len(long_) <= hi_l and lo_s <= len(short) <= hi_s):
            continue
        if short.index(cur) < 2:              # the dog sees the cloth from a cell away first
            continue
        for k in (3, 4):                      # stairs, a flat cell (or two), the exit cell
            s = long_[-k]
            if s != short[-k] or long_[-k - 1] != short[-k - 1] or s == cur:
                continue
            if len(adj[s]) != 2 or not _straight(long_, len(long_) - k):
                continue
            if cur in (long_[-k - 1], long_[-k + 1]):
                continue
            L = {'edges': edges, 'adj': adj, 'start': start, 'exit': exit_cell,
                 'curtain': cur, 'stairs': s, 'long': long_, 'short': short}
            if dead_ends:
                busy = {start, exit_cell, cur, s, long_[-k - 1], long_[-k + 1]}
                # no room against the curtain cell's walls (caven 2026-11-12)
                ends = [c for c in sorted(adj) if len(adj[c]) == 1 and c not in busy
                        and abs(c[0] - cur[0]) + abs(c[1] - cur[1]) != 1]
                if len(ends) < dead_ends:
                    continue
                L['dead_ends'] = ends
            return L
    raise RuntimeError('no shortcut layout found')


def shortcut_course(seed, cols=4, rows=6, cell=1.0, n_obstacles=17, long_share=(0.6, 0.8),
                    short_share=(0.3, 0.5), rooms=0):
    """rooms > 0 (preview, caven 2026-11-12, not yet a course rule): that many scene rooms
    (rooms.py), each in a dead-end cell, a different room type each. Survivors and QR codes stay
    on random walls, never in a room or the curtain cell. rooms=0 gives exactly the courses it always did."""
    rng = random.Random(seed * 7919 + 11)
    L = layout(rng, cols, rows, long_share, short_share, dead_ends=rooms)
    adj, start, exit_cell, cur, stairs = L['adj'], L['start'], L['exit'], L['curtain'], L['stairs']
    short, long_ = L['short'], L['long']
    parent = {start: None}
    todo = [start]
    while todo:
        c = todo.pop(0)
        for n in sorted(adj[c]):
            if n not in parent:
                parent[n] = c
                todo.append(n)

    def heading(c):
        p = parent[c]
        return (c[0] - p[0], c[1] - p[1])

    def straight(c):
        nb = adj[c]
        return len(nb) == 2 and nb[0][0] + nb[1][0] == 2 * c[0] and nb[0][1] + nb[1][1] == 2 * c[1]

    si = long_.index(stairs)
    flat = {start, exit_cell, cur, long_[si - 1], long_[si + 1]}
    room_at = {}
    if rooms:
        ends = list(L['dead_ends'])
        rng.shuffle(ends)
        kinds_r = list(ROOM_TYPES)
        rng.shuffle(kinds_r)
        room_at = {c: kinds_r[i % len(kinds_r)] for i, c in enumerate(ends[:rooms])}
        flat |= set(room_at)
    free = [c for c in parent if c not in flat and c != stairs]
    rng.shuffle(free)
    terrain = free[:max(0, n_obstacles - 2)]
    kinds = list(ALL_TERRAIN)
    rng.shuffle(kinds)
    obstacle = {stairs: 'stairs'}
    for i, c in enumerate(terrain):
        obstacle[c] = kinds[i % len(kinds)] if i < len(kinds) else rng.choice(ALL_TERRAIN)
    # triangles and blocks stand in turn cells too: caven 2026-11-11, only the stairs and the
    # curtain are always straight through on the real course. But the sim's triangles model
    # (a ramp ridge 23 cm high beside a 20 cm ledge) has no way out sideways that isn't a drop:
    # seed 503 fell there in 4 of rounds 52-57. Gravel takes its place in a turn
    for c in list(obstacle):
        if obstacle[c] == 'terrain_triangles' and not straight(c):
            obstacle[c] = 'terrain_gravel'

    world = []

    def w(x1, y1, x2, y2):
        world.append({'type': 'wall', 'x1': round(x1, 3), 'y1': round(y1, 3), 'x2': round(x2, 3),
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
    a = 3.0
    w(-a, -a, W + a, -a)
    w(-a, H + a, W + a, H + a)
    w(-a, -a, -a, H + a)
    w(W + a, -a, W + a, H + a)
    for cx in range(cols):
        for cy in range(rows):
            for d in ((1, 0), (0, 1)):
                c, n = (cx, cy), (cx + d[0], cy + d[1])
                if n[0] >= cols or n[1] >= rows or frozenset((c, n)) in L['edges']:
                    continue
                if d == (1, 0):
                    w((cx + 1) * cell, cy * cell, (cx + 1) * cell, (cy + 1) * cell)
                else:
                    w(cx * cell, (cy + 1) * cell, (cx + 1) * cell, (cy + 1) * cell)

    width, depth = round(cell - 0.1, 2), round(cell, 2)
    for c in sorted(parent):
        cx, cy = _centre(c, cell)
        kind = obstacle.get(c)
        if kind is None:
            world.append({'type': 'floor_platform', 'x': round(cx, 3), 'y': round(cy, 3),
                          'size': cell, 'height': PLATFORM_H})
            continue
        st = heading(c)
        yaw = DIRS[st]
        ux, uy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        half = (0.50 if kind == 'stairs' else depth) / 2
        fx, fy = cx - half * ux, cy - half * uy
        o = {'type': kind, 'x': round(fx, 3), 'y': round(fy, 3), 'yaw_deg': yaw}
        if kind == 'stairs':
            # on the course base like every other cell: its steps measure 15 and 10 cm from the
            # flat cells either side. Standing on the ground in a 10 cm pit they read as a 5 cm
            # step, the detector typed them terrain_cell and no run of 4x6b rounds 45-48 crossed
            # them as stairs
            world.append({'type': 'floor_platform', 'x': round(cx, 3), 'y': round(cy, 3),
                          'size': cell, 'height': PLATFORM_H})
            o['base'] = PLATFORM_H
        if kind != 'stairs':
            o.update(width=width, depth=depth)
            left = (-st[1], st[0])
            sides = sorted({'left' if (n[0] - c[0], n[1] - c[1]) == left else 'right'
                            for n in adj[c] if (n[0] - c[0], n[1] - c[1]) in
                            (left, (-left[0], -left[1]))})
            if kind == 'terrain_triangles' and sides == ['right']:
                # the sim's triangles cell has its 20 cm ledge on the right half: a turn out on
                # that side is a step down off the ledge sideways, a fall every time (4x6b round
                # 52 seed 503). Turn the cell round (it is the same from both ends) so the way
                # on is past the ramps
                o.update(x=round(cx + half * ux, 3), y=round(cy + half * uy, 3),
                         yaw_deg=round(math.degrees(math.atan2(-uy, -ux)), 1))
                sides = ['left']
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
    k = short.index(cur)
    d = (short[k + 1][0] - cur[0], short[k + 1][1] - cur[1])
    cx, cy = _centre(cur, cell)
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
                       'route': [list(r) for r in short], 'long_route': [list(r) for r in long_],
                       'time_limit': TIME_LIMIT, 'terrain_mode': 'challenge'},
        'expect': {'arena': True},
        'layout_seed': seed,
    }
    if not rooms:
        sc['objectives'] = place_objectives(sc, rng, n_qr=3, n_scene=3)
        return sc
    # the rooms are props only: survivors go on random walls like the QR codes (caven
    # 2026-11-12), never in a room or the curtain cell
    sc['rooms'] = []
    for c, kind in sorted(room_at.items()):
        (n,) = adj[c]
        d = (n[0] - c[0], n[1] - c[1])            # the open side: the room faces it
        cx, cy = _centre(c, cell)
        back = cell / 2 - 0.025                   # inner face of the back wall (5 cm walls)
        sc['rooms'].append({'type': kind, 'cell': list(c),
                            'x': round(cx - d[0] * back, 3), 'y': round(cy - d[1] * back, 3),
                            'yaw_deg': DIRS[d], 'base': PLATFORM_H})
    held = [{'type': 'room', 'x': r['x'], 'y': r['y'], 'yaw_deg': r['yaw_deg'], 'depth': cell}
            for r in sc['rooms']]
    held.append({'type': 'room', 'x': cur[0] * cell, 'y': (cur[1] + 0.5) * cell, 'yaw_deg': 0.0,
                 'depth': cell})
    # walls of plain floor cells first, then (rooms take floor cells, so a course can run short)
    # walls of terrain cells. Never in a room or the start, and nothing on any wall of the
    # curtain cell, either face (caven 2026-11-12)
    def off_curtain(o):
        return not (cur[0] * cell - 0.05 <= o['x'] <= (cur[0] + 1) * cell + 0.05 and
                    cur[1] * cell - 0.05 <= o['y'] <= (cur[1] + 1) * cell + 0.05)
    keep = [o for o in sc['world'] if o['type'] in ('wall', 'stairs')] + held
    spots, seen = [], set()
    for world in (sc['world'] + held, keep):
        for o in place_objectives(dict(sc, world=world), rng, n_qr=0, n_scene=12):
            if off_curtain(o) and (o['x'], o['y']) not in seen:
                seen.add((o['x'], o['y']))
                spots.append(o)
    objs = [dict(o, type=kind) for kind, o in zip(['qr_code'] * 3 + ['survivor'] * 3, spots)]
    sc['objectives'] = objs
    return sc
