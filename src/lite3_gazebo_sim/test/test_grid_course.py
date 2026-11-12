"""Grid courses: cells side by side, every obstacle on the way from the start to the exit."""

import pytest

from lite3_gazebo_sim.arena import gt_obstacles
from lite3_gazebo_sim.grid_course import BLOCK_HEIGHTS, generate
from lite3_gazebo_sim.sdf_world import build_world_sdf


def _walls(sc):
    return [o for o in sc['world'] if o['type'] == 'wall']


def _blocked(walls, a, b, cell):
    """Is there a wall panel on the edge between neighbouring cells a and b?"""
    if a[0] != b[0]:                      # vertical edge at x
        x = max(a[0], b[0]) * cell
        y0, y1 = a[1] * cell, (a[1] + 1) * cell
        return any(abs(w['x1'] - x) < 1e-3 and abs(w['x2'] - x) < 1e-3
                   and min(w['y1'], w['y2']) <= y0 + 0.05 and max(w['y1'], w['y2']) >= y1 - 0.05
                   for w in walls)
    y = max(a[1], b[1]) * cell
    x0, x1 = a[0] * cell, (a[0] + 1) * cell
    return any(abs(w['y1'] - y) < 1e-3 and abs(w['y2'] - y) < 1e-3
               and min(w['x1'], w['x2']) <= x0 + 0.05 and max(w['x1'], w['x2']) >= x1 - 0.05
               for w in walls)


@pytest.mark.parametrize('seed', range(6))
def test_every_obstacle_must_be_crossed(seed):
    sc = generate(seed)
    info = sc['arena_info']
    cols, rows, cell = info['cols'], info['rows'], info['cell']
    kinds = sorted(k for _, k, _ in gt_obstacles(sc))
    assert kinds == ['stairs', 'terrain_blocks', 'terrain_triangles', 'terrain_troughs']
    route = [tuple(c) for c in info['route']]
    obstacle_cells = set()
    for o in sc['world']:
        if o['type'] != 'wall':
            # the entry face is just inside the obstacle cell
            for c in route:
                if c[0] * cell <= o['x'] <= (c[0] + 1) * cell and \
                        c[1] * cell <= o['y'] <= (c[1] + 1) * cell:
                    obstacle_cells.add(c)
    walls = _walls(sc)
    # flood fill from the start without stepping onto an obstacle cell: the exit cell is not reached
    seen, todo = {route[0]}, [route[0]]
    while todo:
        c = todo.pop()
        for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            n = (c[0] + d[0], c[1] + d[1])
            if not (0 <= n[0] < cols and 0 <= n[1] < rows) or n in seen or n in obstacle_cells:
                continue
            if _blocked(walls, c, n, cell):
                continue
            seen.add(n)
            todo.append(n)
    assert route[-1] not in seen
    # blocks use the measured heights, with gaps
    blocks = [o for o in sc['world'] if o['type'] == 'terrain_blocks']
    assert blocks[0]['heights'] == BLOCK_HEIGHTS and blocks[0]['empty'] > 0


def test_grid_course_builds_in_gazebo():
    sdf = build_world_sdf(generate(2))
    assert '<model name="terrain_blocks_' in sdf and '<model name="terrain_triangles_' in sdf


@pytest.mark.parametrize('seed', range(10))
def test_mixed_courses(seed):
    """The mixed set: sizes up to 5 x 6 cells, one stairs, objectives on walls of floor cells."""
    from lite3_gazebo_sim.grid_course import SIZES, mixed
    sc = mixed(seed)
    info = sc['arena_info']
    assert (info['cols'], info['rows'], info['cell']) in SIZES
    kinds = [o['type'] for o in sc['world'] if o['type'] != 'wall']
    assert kinds.count('stairs') == 1 and len(kinds) >= 3
    objs = sc['objectives']
    assert {o['type'] for o in objs} == {'qr_code', 'survivor'}
    W, H = info['cols'] * info['cell'], info['rows'] * info['cell']
    for o in objs:
        assert 0 < o['x'] < W and 0 < o['y'] < H
    assert 'qr_code_0' in build_world_sdf(sc)
    assert sc['crossing_params']['walk_gait'] == 'rug_h_step'


def test_objective_seen_needs_a_view_from_the_front():
    from lite3_gazebo_sim.practice import objective_seen
    qr = {'type': 'qr_code', 'x': 1.0, 'y': 0.0, 'yaw_deg': 180.0}     # on a wall, facing -x
    assert objective_seen(qr, [(0.0, 0.0, 0.0)], [])
    assert not objective_seen(qr, [(0.0, 0.0, 90.0)], [])                # looking away
    assert not objective_seen(qr, [(2.0, 0.0, 180.0)], [])               # from behind the wall
    assert not objective_seen(qr, [(0.0, 0.0, 0.0)], [(0.5, -1, 0.5, 1)])  # a wall in between
    assert not objective_seen(qr, [(-2.5, 0.0, 0.0)], [])                # too far
