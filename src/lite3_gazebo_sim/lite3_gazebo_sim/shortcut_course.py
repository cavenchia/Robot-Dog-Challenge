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
from .grid_course import ALL_TERRAIN, BLOCK_EMPTY, BLOCK_HEIGHTS, place_objectives
from .rooms import PANEL_U, ROOM_TYPES

from lite3_obstacle_crossing.names import SIM_TERRAIN

PLATFORM_H = 0.10
TIME_LIMIT = 300.0
CURTAIN_TOP = 1.0          # booklet v5: mounted about 1 m high (was 0.90)
# walls ~45 cm above the cell floor, ~55 cm above the ground (measured 2026-11-03), one OSB
# board thick: no separate cell side walls (caven 2026-11-12)
COURSE_WALL_H = 0.55
BOARD_T = 0.02             # OSB board thickness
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


SIDE_USE = (0.02, 0.96)    # usable stretch of a room side wall, from the back wall's inner face
POSTER_W, QR_W, PANEL_GAP = 0.40, 0.15, 0.03


def _room_wall_gap(kind, left):
    """Longest stretch (u0, u1) of a room's left (left=True, looking from the back wall into the
    cell) or right side wall, from the back wall, that no prop standing against it covers above
    15 cm."""
    from .rooms import ROOMS
    sgn = 1 if left else -1
    blocked = []
    for _, (du, dv, dz), (u, v, z) in ((p[0], p[1], p[2]) for p in ROOMS[kind]):
        if sgn * (v + sgn * dv / 2) > 0.475 - 0.06 and z + dz / 2 > 0.15:
            blocked.append((u - du / 2 - 0.02, u + du / 2 + 0.02))
    best, a = (0.0, 0.0), SIDE_USE[0]
    for b0, b1 in sorted(blocked) + [(SIDE_USE[1], SIDE_USE[1])]:
        if min(b0, SIDE_USE[1]) - a > best[1] - best[0]:
            best = (a, min(b0, SIDE_USE[1]))
        a = max(a, b1)
    return best


def _room_panels(sc, rng, room_at, cell, n_qr=3, n_surv=3, qr_with_survivor=False):
    """QR codes and survivors (TA 2026-11-13, caven 2026-11-13 for survivors too): only on the
    left or right wall of a scene room, clear of its props, never on a corridor wall; at most one
    QR code and one survivor per room, and both may share a wall. Returns the objectives."""
    walls = []                                 # (room, left?, (u0, u1))
    for r in sc['rooms']:
        for left in (True, False):
            g = _room_wall_gap(r['type'], left)
            if g[1] - g[0] >= QR_W + 0.04:
                walls.append((r, left, g))
    by_room = {}
    for w in walls:
        by_room.setdefault(id(w[0]), []).append(w)
    best = {}
    for _ in range(50):                        # a draw with every panel placed
        placed = {}                            # (room id, left) -> [(kind, width)]
        # survivors first (the 40 cm poster needs the long clear wall), then the QR codes in
        # what is left, each kind in different rooms
        for kind, width, n in (('survivor', POSTER_W, n_surv), ('qr_code', QR_W, n_qr)):
            cand = []
            for r in sc['rooms']:
                if kind == 'qr_code' and qr_with_survivor and \
                        not any(k == 'survivor' for (rid, _), its in placed.items()
                                if rid == id(r) for k, _ in its):
                    # booklet v5: QR codes only in rooms with a survivor
                    continue
                fits = []
                for r_, left, g in by_room.get(id(r), []):
                    used = sum(w + PANEL_GAP for _, w in placed.get((id(r), left), []))
                    if g[1] - g[0] >= used + width + 0.02:
                        fits.append(left)
                if fits:
                    cand.append((r, fits))
            rng.shuffle(cand)
            for r, fits in cand[:n]:
                placed.setdefault((id(r), rng.choice(fits)), []).append((kind, width))
        if sum(map(len, placed.values())) > sum(map(len, best.values())):
            best = placed
        if sum(map(len, best.values())) == n_surv + n_qr:
            break
    placed = best
    objs = []
    off = cell / 2 - BOARD_T / 2 - 0.006
    for r in sc['rooms']:
        y = math.radians(r['yaw_deg'])
        m = (math.cos(y), math.sin(y))         # into the cell, towards the open side
        for left in (True, False):
            items = placed.get((id(r), left))
            if not items:
                continue
            d = (-m[1], m[0]) if left else (m[1], -m[0])
            g = _room_wall_gap(r['type'], left)
            rng.shuffle(items)
            need = sum(w for _, w in items) + PANEL_GAP * (len(items) - 1)
            u = g[0] + rng.uniform(0.02, max(0.02, g[1] - g[0] - need - 0.02))
            for kind, w in items:
                c = u + w / 2
                objs.append({'type': kind, 'room': sc['rooms'].index(r),
                             'x': round(r['x'] + m[0] * c + d[0] * off, 3),
                             'y': round(r['y'] + m[1] * c + d[1] * off, 3),
                             'yaw_deg': round(math.degrees(math.atan2(-d[1], -d[0])), 1)})
                u += w + PANEL_GAP
    order = {'qr_code': 0, 'survivor': 1}
    return sorted(objs, key=lambda o: order[o['type']])


def layout(rng, cols=4, rows=6, long_share=(0.6, 0.8), short_share=(0.3, 0.5), tries=200000,
           dead_ends=0, start=(0, 0), curtain_from=2):
    """Maze edges with the curtain cell joined in, plus the two ways out. Returns a dict or
    raises. dead_ends > 0: also that many cells for scene rooms ('dead_ends' in the dict), each
    joined to the maze as a leaf (one open side). dead_ends=0 gives the same layouts as before."""
    n = cols * rows
    lo_l, hi_l = math.ceil(long_share[0] * n), math.floor(long_share[1] * n)
    lo_s, hi_s = math.ceil(short_share[0] * n), math.floor(short_share[1] * n)
    cells = [(x, y) for x in range(cols) for y in range(rows)]
    for _ in range(tries):
        exit_cell = (rng.randrange(cols), rows - 1)
        cur = rng.choice([c for c in cells if c not in (start, exit_cell)])
        ax = rng.choice(((1, 0), (0, 1)))
        n1, n2 = (cur[0] - ax[0], cur[1] - ax[1]), (cur[0] + ax[0], cur[1] + ax[1])
        if not all(0 <= c[0] < cols and 0 <= c[1] < rows for c in (n1, n2)) or start in (n1, n2):
            continue
        rooms = set()
        if dead_ends:
            # the room cells first (caven 2026-11-13: 4-6 rooms, more than a maze leaves dead
            # ends): never the start, exit or curtain cell, nor beside the curtain cell
            # (caven 2026-11-12); each joins the maze as a leaf, so it is a dead end
            cand = [c for c in cells if c not in (start, exit_cell, cur)
                    and abs(c[0] - cur[0]) + abs(c[1] - cur[1]) != 1]
            if len(cand) < dead_ends:
                continue
            rooms = set(rng.sample(cand, dead_ends))
        tree = _tree(rng, set(cells) - {cur} - rooms, start, rng.choice((0.4, 0.6, 0.8)))
        if tree is None:
            continue
        joined = True
        for r in sorted(rooms):
            nb = [(r[0] + d[0], r[1] + d[1]) for d in D4]
            nb = [q for q in nb if 0 <= q[0] < cols and 0 <= q[1] < rows
                  and q not in rooms and q != cur]
            if not nb:
                joined = False
                break
            tree = tree | {frozenset((r, rng.choice(nb)))}
        if not joined:
            continue
        edges = tree | {frozenset((cur, n1)), frozenset((cur, n2))}
        adj = _adj(edges)
        long_ = _bfs(_adj(tree), start, exit_cell)
        short = _bfs(adj, start, exit_cell)
        if cur not in short or not (lo_l <= len(long_) <= hi_l and lo_s <= len(short) <= hi_s):
            continue
        if short.index(cur) < curtain_from:   # the dog sees the cloth from a cell away first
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
                L['dead_ends'] = sorted(rooms)
            return L
    raise RuntimeError('no shortcut layout found')


def shortcut_course(seed, cols=4, rows=6, cell=1.02, n_obstacles=17, long_share=(0.6, 0.8),
                    short_share=(0.3, 0.5), rooms=0, booklet=5):
    """rooms: that many scene rooms (rooms.py), or a random count from a (lo, hi) range, each in
    a dead-end cell, room types repeating only once all are used. QR codes and survivors hang
    only on the side walls of the rooms (TA and caven, 2026-11-13). rooms=0 gives exactly the
    courses it always did."""
    rng = random.Random(seed * 7919 + 11)
    if isinstance(rooms, (tuple, list)):
        rooms = rng.randint(*rooms)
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

    def w(x1, y1, x2, y2, hall=False):
        o = {'type': 'wall', 'x1': round(x1, 3), 'y1': round(y1, 3), 'x2': round(x2, 3),
             'y2': round(y2, 3), 'height': COURSE_WALL_H}
        if not hall:
            # one OSB board thick, with joints and slots the LiDAR sees through (sdf_world)
            o.update(thick=BOARD_T, boards=True)
        world.append(o)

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
    w(-a, -a, W + a, -a, True)
    w(-a, H + a, W + a, H + a, True)
    w(-a, -a, -a, H + a, True)
    w(W + a, -a, W + a, H + a, True)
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
            # one board per wall, like the real course (caven 2026-11-12): the cell's own side
            # walls go, the course walls (or the open side) stand in their place
            o['open_sides'] = ['left', 'right']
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
    # the rooms are props only (caven 2026-11-12)
    sc['rooms'] = []
    for c, kind in sorted(room_at.items()):
        (n,) = adj[c]
        d = (n[0] - c[0], n[1] - c[1])            # the open side: the room faces it
        cx, cy = _centre(c, cell)
        back = cell / 2 - BOARD_T / 2              # inner face of the back wall
        sc['rooms'].append({'type': kind, 'cell': list(c),
                            'x': round(cx - d[0] * back, 3), 'y': round(cy - d[1] * back, 3),
                            'yaw_deg': DIRS[d], 'base': PLATFORM_H})
    # QR codes and survivors: only on the side walls of the rooms (TA and caven, 2026-11-13)
    if booklet >= 5:
        # booklet v5: two survivors, one QR code in a survivor's room
        objs = _room_panels(sc, rng, room_at, cell, n_qr=1, n_surv=2, qr_with_survivor=True)
    else:
        objs = _room_panels(sc, rng, room_at, cell)
    # each room is a scan item too: photographed at its main prop, from the open side
    for k, r in enumerate(sc['rooms']):
        y = math.radians(r['yaw_deg'])
        u = PANEL_U[r['type']]
        objs.append({'type': r['type'], 'room': k, 'x': round(r['x'] + u * math.cos(y), 3),
                     'y': round(r['y'] + u * math.sin(y), 3),
                     'yaw_deg': r['yaw_deg']})
    sc['objectives'] = objs
    if booklet >= 5:
        sc['missions'] = _missions(sc, rng)
        for st in sc['mission']['steps']:
            if 'explore' in st:
                st['explore']['missions'] = {
                    'rooms': [m['room_type'] for m in sc['missions'] if m['id'] in ('M01', 'M02')],
                    'survivors': sum(1 for m in sc['missions'] if m['task'] == 'survivor'),
                    'qr': sum(1 for m in sc['missions'] if m['task'] == 'qr')}
    return sc


def _missions(sc, rng):
    """Booklet v5's five fixed missions, in sim terms: M01 (object) and M02 (hazard) are
    scans of two rooms named by type (types found once on the course first), M03 and M05 the
    two survivors (M03 the one in the QR code's room), M04 the QR code (its message names the
    room type of the other survivor)."""
    objs = sc['objectives']
    rooms = [k for k, o in enumerate(objs) if o['type'].startswith('room_')]
    types = [objs[k]['type'] for k in rooms]
    uniq = [k for k in rooms if types.count(objs[k]['type']) == 1]
    rest = [k for k in rooms if k not in uniq]
    rng.shuffle(uniq)
    rng.shuffle(rest)
    pick = (uniq + rest)[:2]
    out = [{'id': m, 'task': t, 'room_type': objs[k]['type'], 'objective': k}
           for m, t, k in zip(('M01', 'M02'), ('object', 'hazard'), pick)]
    qr = [k for k, o in enumerate(objs) if o['type'] == 'qr_code']
    surv = [k for k, o in enumerate(objs) if o['type'] == 'survivor']
    room_type = {o['room']: o['type'] for o in objs if o['type'].startswith('room_')}
    if qr:
        surv.sort(key=lambda k: objs[k]['room'] != objs[qr[0]]['room'])
    for m, k in zip(('M03', 'M05'), surv):
        out.append({'id': m, 'task': 'survivor', 'room_type': room_type[objs[k]['room']],
                    'objective': k})
    if qr:
        other = [k for k in surv[1:2]]
        out.append({'id': 'M04', 'task': 'qr', 'objective': qr[0],
                    'message': (f'survivor 2 is in a {room_type[objs[other[0]]["room"]]}'
                                if other else '')})
    return sorted(out, key=lambda m: m['id'])
