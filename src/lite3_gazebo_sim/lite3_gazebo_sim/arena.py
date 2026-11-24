"""Random walled arenas like the booklet's Figure 1: a grid of cells with walls, doorways,
curtains, terrain cells and the stairs, a start cell and an exit to the Drone Launch Area.

Nothing here is given to the robot except the mission, which says: explore inside these bounds
(the arena outline relative to where the dog starts, which the team can measure on the day),
then leave by the exit. Obstacles, doorways and the exit have to be found during the run.

An arena:
  * cols x rows cells of `cell` metres, 60 cm walls; the start cell is bottom-left, the dog
    facing up the arena (+y); the exit is a gap in the top wall above a random top cell,
  * the cells form a random tree (one route between any two cells), so every obstacle on the
    route from the start to the exit has to be crossed, and side branches are dead ends,
  * on that route: the stairs and terrain cells sit in cells the route goes straight through
    (filler walls beside the stairs, so the only way on is over them), curtains hang in
    doorways between two plain cells.

  ros2 run lite3_gazebo_sim random_arena --seed 3 --out /tmp/arena_3.yaml
"""

import argparse
import math
import random

import yaml

from lite3_obstacle_crossing.names import TERRAIN, thing_name

DIRS = {(0, 1): 90.0, (0, -1): -90.0, (1, 0): 0.0, (-1, 0): 180.0}
WALL_H = 0.6
DOOR_GAP = 1.0
# Obstacles are named by what they are (docs/NAMING.md); names.DETECTED_AS says which detector
# types count as right for each.
# A tuple is any of those gaits. H-Step (15 cm) is accepted on every terrain cell: a run of cells
# back to back is crossed in one go in the highest-step gait (crossing_manager.multi_cell_gait)
EXPECT_GAIT = {'stairs': 'rug_h_step', 'curtain': ('flat_slow', 'rug_h_step', 'rug_general'), 'terrain_blocks': ('rug_h_step', 'rug_general'),
               **{t: ('rug_general', 'rug_h_step') for t in TERRAIN if t != 'terrain_blocks'}}
# along-path size of each obstacle, from its entry face (for the ground-truth entries)
DEPTH = {'stairs': 0.50, 'curtain': 0.0,
         **{t: 1.1 for t in TERRAIN}}                # cell 1.04-1.12 m (2026-11-03)
# terrain cells a random arena draws from (--terrain-kinds). The default is the booklet's three:
# the detector finds those reliably in Gazebo. terrain_blocks and terrain_troughs are the lab's
# real cells; the blocks need max_rough_entry_step 0.22 to be crossed at all (notes/obstacles.md).
BOOKLET_CELLS = ('terrain_slats', 'terrain_pipe', 'terrain_diagonal')


def _tree(cols, rows, rng):
    """Random spanning tree of the grid (randomised DFS). Returns a set of frozenset edges."""
    seen = {(0, 0)}
    stack = [(0, 0)]
    edges = set()
    while stack:
        c = stack[-1]
        nbrs = [(c[0] + d[0], c[1] + d[1]) for d in DIRS]
        nbrs = [n for n in nbrs if 0 <= n[0] < cols and 0 <= n[1] < rows and n not in seen]
        if not nbrs:
            stack.pop()
            continue
        n = rng.choice(nbrs)
        edges.add(frozenset((c, n)))
        seen.add(n)
        stack.append(n)
    return edges


def _path(edges, a, b):
    """Cells on the tree route from a to b."""
    adj = {}
    for e in edges:
        p, q = tuple(e)
        adj.setdefault(p, []).append(q)
        adj.setdefault(q, []).append(p)
    prev = {a: None}
    todo = [a]
    while todo:
        c = todo.pop(0)
        for n in adj.get(c, []):
            if n not in prev:
                prev[n] = c
                todo.append(n)
    out = [b]
    while out[-1] != a:
        out.append(prev[out[-1]])
    return out[::-1]


def _centre(c, cell):
    return (c[0] + 0.5) * cell, (c[1] + 0.5) * cell


def generate(seed, cols=3, rows=4, cell=2.0, n_terrain=1, n_curtains=1, stairs=True,
             atrium=3.0, max_tries=500, terrain_kinds=BOOKLET_CELLS):
    rng = random.Random(seed)
    for _ in range(max_tries):
        sc = _try(rng, cols, rows, cell, n_terrain, n_curtains, stairs, atrium, terrain_kinds)
        if sc is not None:
            sc['layout_seed'] = seed
            return sc
    raise RuntimeError(f'no arena for seed {seed}')


def _try(rng, cols, rows, cell, n_terrain, n_curtains, stairs, atrium=3.0,
         terrain_kinds=BOOKLET_CELLS):
    edges = _tree(cols, rows, rng)
    start = (0, 0)
    exit_cell = (rng.randrange(cols), rows - 1)
    route = _path(edges, start, exit_cell)
    # the route leaves through the top wall of the exit cell
    steps = [(route[k + 1][0] - route[k][0], route[k + 1][1] - route[k][1])
             for k in range(len(route) - 1)] + [(0, 1)]
    degree = {}
    for e in edges:
        for c in e:
            degree[c] = degree.get(c, 0) + 1
    # entered and left on opposite sides, and no side branches (nothing else opens off it)
    straight = [k for k in range(1, len(route) - 1)
                if steps[k - 1] == steps[k] and degree.get(route[k], 0) == 2]
    want = n_terrain + (1 if stairs else 0)
    if len(straight) < want:
        return None
    picks = rng.sample(straight, want)
    # obstacle cells need plain cells before and after them (room to line up and to step off)
    taken = set()
    for k in picks:
        if k - 1 in taken or k + 1 in taken:
            return None
        taken.add(k)
    kinds = (['stairs'] if stairs else []) + ['terrain'] * n_terrain
    rng.shuffle(kinds)
    obstacle_cells = dict(zip(picks, kinds))
    # curtains: doorways on the route between two plain cells, not next to obstacle cells
    doors = [k for k in range(len(route) - 1)
             if k not in obstacle_cells and k + 1 not in obstacle_cells and k >= 1
             and k - 1 not in obstacle_cells and k + 2 not in obstacle_cells]
    if len(doors) < n_curtains:
        return None
    curtain_edges = set(rng.sample(doors, n_curtains))

    world, gt = [], []
    w = lambda x1, y1, x2, y2: world.append(  # noqa: E731
        {'type': 'wall', 'x1': round(x1, 3), 'y1': round(y1, 3), 'x2': round(x2, 3),
         'y2': round(y2, 3), 'height': WALL_H})
    # outer walls, with the exit gap in the top one
    W, H = cols * cell, rows * cell
    w(0, 0, W, 0)
    w(0, 0, 0, H)
    w(W, 0, W, H)
    ex0 = exit_cell[0] * cell
    if ex0 > 0:
        w(0, H, ex0, H)
    if ex0 + cell < W:
        w(ex0 + cell, H, W, H)
    # the hall round the arena (the venue walls, the Drone Launch Area beyond the exit): the
    # LiDAR needs something to hit through the exit gap to map the floor out there
    if atrium > 0:
        a = atrium
        w(-a, -a, W + a, -a)
        w(-a, H + a, W + a, H + a)
        w(-a, -a, -a, H + a)
        w(W + a, -a, W + a, H + a)
    # inner walls: every grid edge not in the tree is a wall; tree edges are open, some are
    # doorways (a wall with a 1 m gap), the curtain ones always
    route_edge = {frozenset((route[k], route[k + 1])): k for k in range(len(route) - 1)}
    for cx in range(cols):
        for cy in range(rows):
            for d in ((1, 0), (0, 1)):
                n = (cx + d[0], cy + d[1])
                if n[0] >= cols or n[1] >= rows:
                    continue
                e = frozenset(((cx, cy), n))
                # the shared edge: from p to q
                if d == (1, 0):
                    p, q = ((cx + 1) * cell, cy * cell), ((cx + 1) * cell, (cy + 1) * cell)
                else:
                    p, q = (cx * cell, (cy + 1) * cell), ((cx + 1) * cell, (cy + 1) * cell)
                if e not in edges:
                    w(*p, *q)
                    continue
                k = route_edge.get(e)
                beside_obstacle = k is not None and (k in obstacle_cells or k + 1 in obstacle_cells)
                door = (k in curtain_edges) or (not beside_obstacle and rng.random() < 0.4)
                if door:
                    mx, my = (p[0] + q[0]) / 2, (p[1] + q[1]) / 2
                    ux, uy = (q[0] - p[0]) / cell, (q[1] - p[1]) / cell
                    g = DOOR_GAP / 2
                    w(p[0], p[1], mx - ux * g, my - uy * g)
                    w(mx + ux * g, my + uy * g, q[0], q[1])
                    if k in curtain_edges:
                        a, b = route[k], route[k + 1]
                        yaw = DIRS[(b[0] - a[0], b[1] - a[1])]
                        world.append({'type': 'curtain', 'x': round(mx, 3), 'y': round(my, 3),
                                      'yaw_deg': yaw, 'gap': DOOR_GAP})
    # obstacles in their cells, facing along the route
    for k, kind in obstacle_cells.items():
        c = route[k]
        yaw = math.radians(DIRS[steps[k]])
        ux, uy = math.cos(yaw), math.sin(yaw)
        cx, cy = _centre(c, cell)
        half = (DEPTH['stairs'] if kind == 'stairs' else 1.1) / 2
        fx, fy = cx - half * ux, cy - half * uy
        o = {'type': kind, 'x': round(fx, 3), 'y': round(fy, 3), 'yaw_deg': DIRS[steps[k]]}
        if kind == 'terrain':
            # the cell fills the corridor (cell - 0.1 wide), so the dog has to cross it
            o.update(type=rng.choice(list(terrain_kinds)), width=round(cell - 0.1, 2), depth=1.1)
            if o['type'] == 'terrain_blocks':
                o['seed'] = rng.randrange(1000)
        world.append(o)
        if kind == 'stairs':
            # fillers from the handrail posts to the cell walls, so the stairs are the only way
            vx, vy = -uy, ux
            for sgn in (1.0, -1.0):
                a = 0.47
                b = cell / 2
                mu = 0.25         # across the middle of the platform
                px, py = fx + mu * ux, fy + mu * uy
                w(px + sgn * a * vx, py + sgn * a * vy, px + sgn * b * vx, py + sgn * b * vy)
    exit_pt = (ex0 + cell / 2, H + 1.5)
    sx, sy = _centre(start, cell)
    first = steps[0] if len(route) > 1 else (0, 1)
    start_yaw = DIRS[first]
    # explore bounds in the START frame (x ahead, y left), as the team would measure them
    c, s = math.cos(math.radians(start_yaw)), math.sin(math.radians(start_yaw))
    corners = [(0, 0), (W, 0), (0, H), (W, H)]
    loc = [(c * (x - sx) + s * (y - sy), -s * (x - sx) + c * (y - sy)) for x, y in corners]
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
        'arena_info': {'cols': cols, 'rows': rows, 'cell': cell, 'exit': [round(v, 2) for v in exit_pt],
                       'route': [list(r) for r in route]},
        'expect': {'arena': True},
    }


def gt_obstacles(sc):
    """The obstacles to score: [(index, type, [(entry_x, entry_y, yaw_rad), ...])]: both faces."""
    out = []
    for i, o in enumerate(sc['world']):
        kind = thing_name(o)
        if kind not in DEPTH:
            continue
        yaw = math.radians(o['yaw_deg'])
        d = o.get('depth', DEPTH[kind]) if kind in TERRAIN else DEPTH[kind]
        fx, fy = o['x'], o['y']
        bx, by = fx + d * math.cos(yaw), fy + d * math.sin(yaw)
        back = math.atan2(math.sin(yaw + math.pi), math.cos(yaw + math.pi))
        out.append((i, kind, [(fx, fy, yaw), (bx, by, back)]))
    return out


def near_obstacle(sc, x, y, margin=0.6, prefer=None):
    """Is (x, y) on or next to one of the scored obstacles? (for false detections)

    prefer(kind) -> bool: when several obstacles are that close (a curtain on a tile's cell
    edge), return one it accepts if there is one, else the first found."""
    found = []
    for i, kind, ents in gt_obstacles(sc):
        (fx, fy, yaw), (bx, by, _) = ents
        o = sc['world'][i]
        half_w = o.get('width', 1.0 if kind == 'curtain' else 0.9) / 2
        ux, uy = math.cos(yaw), math.sin(yaw)
        dx, dy = x - fx, y - fy
        a, b = ux * dx + uy * dy, -uy * dx + ux * dy
        if -margin <= a <= DEPTH[kind] + margin and abs(b) <= half_w + margin:
            if prefer is None or prefer(kind):
                return kind
            found.append(kind)
    return found[0] if found else None


def main(argv=None):
    ap = argparse.ArgumentParser(description='Random walled practice arena (scenario file).')
    ap.add_argument('--seed', type=int, default=None)
    ap.add_argument('--out', default=None)
    ap.add_argument('--cols', type=int, default=3)
    ap.add_argument('--rows', type=int, default=4)
    ap.add_argument('--cell', type=float, default=2.0)
    ap.add_argument('--terrain', type=int, default=1)
    ap.add_argument('--curtains', type=int, default=1)
    ap.add_argument('--terrain-kinds', nargs='+', default=list(BOOKLET_CELLS),
                    choices=list(TERRAIN), help='terrain cells to draw from (thing names)')
    ap.add_argument('--atrium', type=float, default=3.0, help='hall walls this far out (0: none)')
    a = ap.parse_args(argv)
    seed = a.seed if a.seed is not None else random.randrange(1_000_000)
    sc = generate(seed, a.cols, a.rows, a.cell, a.terrain, a.curtains, atrium=a.atrium,
                  terrain_kinds=a.terrain_kinds)
    text = yaml.safe_dump(sc, sort_keys=False, default_flow_style=None)
    if a.out:
        with open(a.out, 'w') as f:
            f.write(text)
        print(a.out)
    else:
        print(text)


if __name__ == '__main__':
    main()
