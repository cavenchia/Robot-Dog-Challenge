"""Courses like the real test mazes (caven, 2026-11-22, with photos of the two test mazes).

  * 3 x 5 cells of 1.02 m, the long side along y: the start in the near row (y = 0), the exit a
    gap in the far wall (y = 5 cells),
  * no course base: the flat cells are the hall floor, and the terrain tiles are OSB boxes, a
    step up of about 20 cm from the floor (LIFT below),
  * terrain: triangles, troughs, blocks and the pipe (pipe top 34 cm up on a 10 cm platform), one each,
  * the curtain hangs on a cell edge, and the cell behind it can be a terrain tile (blocks or the
    pipe in both test mazes),
  * scene rooms in dead ends, the stairs crossed straight.

Random courses reuse shortcut_course.layout (the curtain closes the one loop, the stairs near the
end of both ways out). The two test mazes are drawn from the photos in TRIALS (seeds 1 and 2:
`challenge_course --real --trial 1`).
"""

import math
import random

from .arena import DIRS, _centre
from .grid_course import BLOCK_EMPTY
from .rooms import PANEL_U, ROOM_TYPES
from . import shortcut_course as S

CELL = 1.02
TIME_LIMIT = 360.0
# caven 25 Nov 2026 19:53Z: troughs and pipe removed from the real course; their cells are bare
# floor now (his card: 'plain floor in their cells')
REAL_TERRAIN = ('terrain_triangles', 'terrain_blocks')
# box height under each tile model, so its top is a ~20 cm step from the floor (caven
# 2026-11-22). The triangles model already has a 10 cm base and a 20 cm ledge
# pipe (caven 23 Nov): a 10 cm platform (6 cm cell floor + 4 cm box), pipe top 34 cm up
PIPE_TOP = 0.34
# triangles straight on the hall floor (caven's measures, notes/obstacles.md, re-confirmed 23 Nov):
# rim ~10 cm (too thin to stand on), ledge ~20 cm, ramps 15-20 deg. The 22 Nov 10 cm box under
# them put the ledge at 30 cm.
LIFT = {'terrain_troughs': 0.10, 'terrain_blocks': 0.05, 'terrain_pipe': 0.04,
        'terrain_triangles': 0.0}
BLOCK_HEIGHTS = [0.10, 0.15]          # on the 5 cm box: block tops 15-20 cm up
BEHIND_CURTAIN = ('terrain_blocks',)
D4 = S.D4


def _adj(edges):
    return S._adj(edges)


def build(spec, seed, rng):
    """spec: cols, rows, edges (set of frozenset cell pairs that are open), kinds {cell: terrain
    or 'stairs'}, curtain (front cell, back cell), start (cell), exit (cell in the far row),
    rooms {cell: room type} (dead ends). Returns the scenario dict."""
    cols, rows, cell = spec['cols'], spec['rows'], CELL
    edges = set(spec['edges'])
    front, back = spec['curtain']
    edges.add(frozenset((front, back)))
    adj = _adj(edges)
    start, exit_cell = spec['start'], spec['exit']
    parent = {start: None}
    todo = [start]
    while todo:
        c = todo.pop(0)
        for n in sorted(adj.get(c, [])):
            if n not in parent:
                parent[n] = c
                todo.append(n)
    assert exit_cell in parent, 'exit not reachable'
    kinds = spec['kinds']

    def heading(c):
        if c == back:
            return (back[0] - front[0], back[1] - front[1])
        p = parent[c]
        return (c[0] - p[0], c[1] - p[1])

    world = []

    def w(x1, y1, x2, y2, hall=False):
        o = {'type': 'wall', 'x1': round(x1, 3), 'y1': round(y1, 3), 'x2': round(x2, 3),
             'y2': round(y2, 3), 'height': S.COURSE_WALL_H}
        if not hall:
            o.update(thick=S.BOARD_T, boards=True)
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
    if spec.get('final_outside'):
        # the real final cell (caven 26 Nov): one more walled cell outside the maze, past the
        # exit gap (mission_auto.yaml final_outside: true)
        w(ex0, H, ex0, H + cell)
        w(ex0 + cell, H, ex0 + cell, H + cell)
        w(ex0, H + cell, ex0 + cell, H + cell)
    a = 3.0
    w(-a, -a, W + a, -a, True)
    w(-a, H + a, W + a, H + a, True)
    w(-a, -a, -a, H + a, True)
    w(W + a, -a, W + a, H + a, True)
    for cx in range(cols):
        for cy in range(rows):
            for d in ((1, 0), (0, 1)):
                c, n = (cx, cy), (cx + d[0], cy + d[1])
                if n[0] >= cols or n[1] >= rows or frozenset((c, n)) in edges:
                    continue
                if d == (1, 0):
                    w((cx + 1) * cell, cy * cell, (cx + 1) * cell, (cy + 1) * cell)
                else:
                    w(cx * cell, (cy + 1) * cell, (cx + 1) * cell, (cy + 1) * cell)

    width, depth = round(cell - 0.1, 2), round(cell, 2)
    for c in sorted(parent):
        kind = kinds.get(c)
        if kind is None:
            continue                          # the hall floor: nothing to add
        cx, cy = _centre(c, cell)
        st = heading(c)
        yaw = DIRS[st]
        ux, uy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        half = (0.50 if kind == 'stairs' else depth) / 2
        fx, fy = cx - half * ux, cy - half * uy
        o = {'type': kind, 'x': round(fx, 3), 'y': round(fy, 3), 'yaw_deg': yaw}
        if kind != 'stairs':
            o.update(width=width, depth=depth, open_sides=['left', 'right'])
            if LIFT.get(kind):
                o['lift'] = LIFT[kind]
        if kind == 'terrain_blocks':
            o.update(seed=rng.randrange(1000), heights=BLOCK_HEIGHTS, empty=BLOCK_EMPTY)
        if kind == 'terrain_pipe':
            o['pipe_top'] = PIPE_TOP
        world.append(o)
        if kind == 'stairs':
            vx, vy = -uy, ux
            px, py = fx + 0.25 * ux, fy + 0.25 * uy
            for sgn in (1.0, -1.0):
                w(px + sgn * 0.47 * vx, py + sgn * 0.47 * vy,
                  px + sgn * cell / 2 * vx, py + sgn * cell / 2 * vy)
    # the curtain on the edge between its two cells, facing the way through it
    d = (back[0] - front[0], back[1] - front[1])
    fcx, fcy = _centre(front, cell)
    world.append({'type': 'curtain', 'x': round(fcx + d[0] * cell / 2, 3),
                  'y': round(fcy + d[1] * cell / 2, 3), 'yaw_deg': DIRS[d],
                  'gap': round(cell - 0.08, 2), 'top': S.CURTAIN_TOP, 'bottom': S.CURTAIN_BOTTOM})

    # ways out, for the picture and the runner: with the curtain and without it
    short = S._bfs(adj, start, exit_cell)
    long_ = S._bfs(_adj(edges - {frozenset((front, back))}), start, exit_cell)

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
            {'exit': {'timeout': 120, **({'final_outside': True} if spec.get('final_outside') else {})}}]},
        'crossing_params': {'walk_gait': 'rug_h_step'},
        'arena_info': {'cols': cols, 'rows': rows, 'cell': cell,
                       'exit': [round(ex0 + cell / 2, 2), round(H + 1.5, 2)],
                       'route': [list(r) for r in short],
                       'long_route': [list(r) for r in long_] if long_ else [],
                       'time_limit': TIME_LIMIT, 'terrain_mode': 'challenge',
                       'course': 'real_3x5',
                       **({'final_outside': True} if spec.get('final_outside') else {})},
        'expect': {'arena': True},
        'layout_seed': seed,
    }
    if spec.get('title'):
        sc['title'] = spec['title']
    sc['rooms'] = []
    for c, kind in sorted(spec['rooms'].items()):
        nb = adj.get(c, [])
        assert len(nb) == 1, f'room {c} is not a dead end'
        n = nb[0]
        d = (n[0] - c[0], n[1] - c[1])
        cx, cy = _centre(c, cell)
        bk = cell / 2 - S.BOARD_T / 2
        sc['rooms'].append({'type': kind, 'cell': list(c), 'x': round(cx - d[0] * bk, 3),
                            'y': round(cy - d[1] * bk, 3), 'yaw_deg': DIRS[d], 'base': 0.0})
    objs = S._room_panels(sc, rng, spec['rooms'], cell, n_qr=1, n_surv=2, qr_with_survivor=True)
    for k, r in enumerate(sc['rooms']):
        y = math.radians(r['yaw_deg'])
        u = PANEL_U[r['type']]
        objs.append({'type': r['type'], 'room': k, 'x': round(r['x'] + u * math.cos(y), 3),
                     'y': round(r['y'] + u * math.sin(y), 3), 'yaw_deg': r['yaw_deg']})
    sc['objectives'] = objs
    sc['missions'] = S._missions(sc, rng)
    for st in sc['mission']['steps']:
        if 'explore' in st:
            st['explore']['missions'] = {
                'rooms': [m['room_type'] for m in sc['missions'] if m['id'] in ('M01', 'M02')],
                'survivors': sum(1 for m in sc['missions'] if m['task'] == 'survivor'),
                'qr': sum(1 for m in sc['missions'] if m['task'] == 'qr')}
    return sc


def _e(*pairs):
    return {frozenset(p) for p in pairs}


# The two test mazes from caven's photos (2026-11-22), turned so the start is in the near row and
# the exit in the far wall: photo column -> y, photo row (from the wall with the exit cell) -> x.
# Room types are the nearest sim models: toolbench = workshop, kitchen = kitchen, cleaning cart
# = bathroom, robot + poster = medical, market stall = electrical (no market model in the sim).
TRIALS = {
    1: dict(
        title='trial maze 1 (photos 22 Nov)',
        cols=3, rows=5, start=(1, 0), exit=(0, 4),
        # (1, 1) troughs and (0, 4) pipe removed 25 Nov: bare floor
        kinds={(0, 1): 'terrain_triangles',
               (0, 3): 'terrain_blocks', (2, 2): 'stairs'},
        curtain=((1, 3), (0, 3)),
        rooms={(0, 0): 'room_workshop', (0, 2): 'room_medical', (2, 0): 'room_kitchen',
               (2, 4): 'room_bathroom'},
        edges=_e(((0, 0), (0, 1)), ((0, 1), (0, 2)), ((0, 3), (0, 4)),
                 # no (1, 2)-(1, 3): a wall between the curtain and the stairs, so the way
                 # to the curtain goes over the stairs (caven 2026-11-22)
                 ((1, 0), (1, 1)), ((1, 1), (1, 2)), ((1, 3), (1, 4)),
                 ((0, 1), (1, 1)),
                 ((1, 1), (2, 1)), ((1, 3), (2, 3)), ((1, 4), (2, 4)),
                 ((2, 0), (2, 1)), ((2, 1), (2, 2)), ((2, 2), (2, 3)))),
    2: dict(
        title='trial maze 2 (photos 22 Nov)',
        cols=3, rows=5, start=(2, 0), exit=(0, 4),
        # (1, 2) troughs and (2, 3) pipe removed 25 Nov: bare floor
        kinds={(1, 1): 'terrain_triangles',
               (2, 1): 'terrain_blocks', (1, 4): 'stairs'},
        curtain=((2, 2), (2, 3)),
        # (0, 3): a room left of the market stall, open to (0, 2) (caven 2026-11-22)
        rooms={(1, 0): 'room_workshop', (1, 3): 'room_electrical', (0, 0): 'room_bathroom',
               (0, 3): 'room_kitchen'},
        edges=_e(((0, 0), (0, 1)), ((0, 1), (0, 2)), ((0, 2), (0, 3)),
                 ((0, 1), (1, 1)), ((0, 2), (1, 2)), ((0, 4), (1, 4)),
                 ((1, 0), (1, 1)), ((1, 1), (1, 2)), ((1, 2), (1, 3)),
                 ((1, 2), (2, 2)), ((1, 4), (2, 4)),
                 ((2, 0), (2, 1)), ((2, 1), (2, 2)), ((2, 3), (2, 4)))),
}


def trial_course(n, final_outside=False):
    spec = dict(TRIALS[n], final_outside=final_outside)
    return build(spec, 900 + n, random.Random(900 + n))


def real_course(seed, cols=3, rows=5, rooms=(3, 4), tries=50):
    """A random course with the real mazes' rules (module doc)."""
    rng = random.Random(seed * 7919 + 23)
    n_rooms = rng.randint(*rooms) if isinstance(rooms, (tuple, list)) else rooms
    for _ in range(tries):
        start = (rng.randrange(cols), 0)
        try:
            # the curtain deeper in than the start row's next cell (row 3 in both test mazes),
            # and the ways out a little freer than the 4x6 shares, or 3x5 gives one shape only
            L = S.layout(rng, cols, rows, long_share=(0.5, 0.85), short_share=(0.3, 0.6),
                         dead_ends=n_rooms, start=start, curtain_from=3)
        except RuntimeError:
            continue
        adj, cur, stairs, short, long_ = L['adj'], L['curtain'], L['stairs'], L['short'], L['long']
        k = short.index(cur)
        front = short[k - 1]
        # the curtain hangs where the short way enters cur; cur keeps its other edge open
        si = long_.index(stairs)
        flat = {start, L['exit'], long_[si - 1], long_[si + 1]} | set(L['dead_ends'])
        free = [c for c in adj if c not in flat and c not in (stairs, cur)]
        rng.shuffle(free)
        kinds = {stairs: 'stairs'}
        terrain = list(REAL_TERRAIN)
        rng.shuffle(terrain)
        if rng.random() < 0.7:               # a tile behind the curtain (both test mazes)
            t = rng.choice(BEHIND_CURTAIN)
            kinds[cur] = t
            terrain.remove(t)
            # caven 2026-11-22: the curtain can hang between two tiles, box on both sides
            if rng.random() < 0.5 and front in free and \
                    any(x != 'terrain_triangles' for x in terrain):
                kinds[front] = next(x for x in terrain if x != 'terrain_triangles')
                terrain.remove(kinds[front])
                free.remove(front)
        if len(free) < len(terrain):
            continue
        for c, t in zip(free, terrain):
            kinds[c] = t

        def straight(c):
            nb = adj[c]
            return len(nb) == 2 and nb[0][0] + nb[1][0] == 2 * c[0] and \
                nb[0][1] + nb[1][1] == 2 * c[1]
        tri = [c for c, t in kinds.items() if t == 'terrain_triangles']
        if tri and not straight(tri[0]):
            # the sim's triangles model has no safe way out sideways (shortcut_course): swap
            # with a straight tile, else make it blocks (troughs removed 25 Nov)
            sw = [c for c, t in kinds.items() if t not in ('stairs', 'terrain_triangles')
                  and c != cur and straight(c)]
            if sw:
                kinds[tri[0]], kinds[sw[0]] = kinds[sw[0]], 'terrain_triangles'
            else:
                kinds[tri[0]] = 'terrain_blocks'
        edges = L['edges'] - {frozenset((front, cur))}
        room_kinds = list(ROOM_TYPES)
        rng.shuffle(room_kinds)
        spec = dict(cols=cols, rows=rows, start=start, exit=L['exit'], kinds=kinds,
                    curtain=(front, cur), edges=edges,
                    rooms={c: room_kinds[i % len(room_kinds)]
                           for i, c in enumerate(sorted(L['dead_ends']))})
        return build(spec, seed, rng)
    raise RuntimeError('no real-maze course found')
