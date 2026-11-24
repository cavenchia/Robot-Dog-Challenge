"""grid_costmap: edge labels from a SLAM-like map, re-checking, the start patch, pass-through
outside the outline."""
import math

import numpy as np

from lite3_navigation.grid_costmap import EdgeLabels, build, edges, render, REOPEN_N

RES = 0.05
CELL = 1.02
# start in the middle of cell (0, 1) of a 5 x 3 grid, facing +x, at map (0.51, 1.53)
START = (0.51, 1.53, 0.0)
BOUNDS = (-0.51, 4.59, -1.53, 1.53)
INFO = (RES, -1.0, -1.0)
H, W = 120, 140          # map from (-1, -1) to (6, 5)


def blank():
    return np.zeros((H, W), dtype=np.int16)


def wall(data, x0, y0, x1, y1, val=100):
    n = int(max(abs(x1 - x0), abs(y1 - y0)) / 0.01) + 1
    for k in range(n):
        x = x0 + (x1 - x0) * k / max(n - 1, 1)
        y = y0 + (y1 - y0) * k / max(n - 1, 1)
        data[int((y + 1.0) / RES), int((x + 1.0) / RES)] = val


def outline(data):
    # course x 0..5.1 (ahead), y 0..3.06; exit gap y 0-1.02 in the far wall x = 5.1
    wall(data, 0, 0, 5.1, 0)
    wall(data, 0, 3.06, 5.1, 3.06)
    wall(data, 0, 0, 0, 3.06)
    wall(data, 5.1, 1.02, 5.1, 3.06)


def test_edge_count():
    # 5 x 3 cells: 6 x 3 'u' edges + 4 x 5 'v' edges
    assert len(edges(BOUNDS, CELL)) == 6 * 3 + 4 * 5


def test_walls_and_gaps():
    d = blank()
    outline(d)
    # (map x, y) = start + (u, v): the 'v' edge at v=-0.51 (map y 1.02) between columns 0, 1 of
    # row 0: map x 0..1.02 -> wall from (0, 1.02) to (1.02, 1.02)
    wall(d, 0, 1.02, 1.02, 1.02)
    lab = EdgeLabels()
    out, ch = build(d, INFO, START, BOUNDS, CELL, lab)
    assert lab.label[('v', 0, 1)] == 'wall'
    assert lab.label[('v', 1, 1)] == 'open'        # seen free floor next door
    assert lab.label[('u', 5, 0)] == 'open'        # the exit gap (u 4.59, v -1.53..-0.51)
    assert lab.label[('u', 5, 1)] == 'wall'
    # the wall line is lethal on the grid edge, the cell middles free
    i, j = int((1.02 + 1.0) / RES), int((0.5 + 1.0) / RES)
    assert out[i, j] == 100
    i, j = int((1.53 + 1.0) / RES), int((1.53 + 1.0) / RES)
    assert out[i, j] == 0


def test_ribs_and_noise_inside_a_cell_are_not_walls():
    d = blank()
    outline(d)
    # trough ribs / scan noise across the middle of cell (1, 1): short occupied bits
    for y in (1.3, 1.5, 1.7):
        wall(d, 1.3, y, 1.6, y)
    lab = EdgeLabels()
    out, _ = build(d, INFO, START, BOUNDS, CELL, lab)
    i, j = int((1.5 + 1.0) / RES), int((1.45 + 1.0) / RES)
    assert out[i, j] < 50                           # lane cost only, not lethal
    assert all(v != 'wall' for k, v in lab.label.items() if k in (('u', 1, 1), ('u', 2, 1)))


def test_drifted_wall_still_on_the_edge():
    d = blank()
    outline(d)
    wall(d, 0, 1.02 + 0.08, 1.02, 1.02 + 0.08)       # 8 cm off the true edge
    lab = EdgeLabels()
    out, _ = build(d, INFO, START, BOUNDS, CELL, lab)
    assert lab.label[('v', 0, 1)] == 'wall'
    # drawn on the grid edge, not where the map put it
    assert out[int((1.02 + 1.0) / RES), int((0.5 + 1.0) / RES)] == 100


def test_wrong_wall_reopens_after_free_maps():
    d = blank()
    outline(d)
    wall(d, 0, 1.02, 1.02, 1.02)
    lab = EdgeLabels()
    build(d, INFO, START, BOUNDS, CELL, lab)
    assert lab.label[('v', 0, 1)] == 'wall'
    d2 = blank()
    outline(d2)
    for k in range(REOPEN_N - 1):
        build(d2, INFO, START, BOUNDS, CELL, lab)
        assert lab.label[('v', 0, 1)] == 'wall'
    build(d2, INFO, START, BOUNDS, CELL, lab)
    assert lab.label[('v', 0, 1)] == 'open'


def test_unseen_wall_strip_keeps_a_wall():
    # the wall's strip goes unknown (dog tilted, scan over the boards): stays a wall
    d = blank()
    outline(d)
    wall(d, 0, 1.02, 1.02, 1.02)
    lab = EdgeLabels()
    build(d, INFO, START, BOUNDS, CELL, lab)
    d2 = blank()
    outline(d2)
    wall(d2, 0, 1.02, 1.02, 1.02, val=-1)
    for _ in range(5):
        build(d2, INFO, START, BOUNDS, CELL, lab)
    assert lab.label[('v', 0, 1)] == 'wall'


def test_never_lethal_at_the_dog():
    d = blank()
    outline(d)
    wall(d, 0, 1.02, 1.02, 1.02)
    lab = EdgeLabels()
    # the dog wedged 0.15 m from that wall
    out, _ = build(d, INFO, START, BOUNDS, CELL, lab, robot=(0.5, 1.17))
    i, j = int((1.02 + 1.0) / RES), int((0.5 + 1.0) / RES)
    assert 0 < out[i, j] < 100
    j2 = int((0.0 + 1.0) / RES) + 1
    assert out[i, int((0.05 + 1.0) / RES)] == 100 or out[i, j2] == 100   # far end still lethal


def test_outside_outline_passes_through():
    d = blank()
    outline(d)
    d[:5, :5] = -1
    d[int((0.5 + 1.0) / RES), int((5.6 + 1.0) / RES)] = 100     # a prop in the final cell
    out = render(d, INFO, START, BOUNDS, CELL, {}, None)
    assert out[0, 0] == -1
    assert out[int((0.5 + 1.0) / RES), int((5.6 + 1.0) / RES)] == 100


def test_lanes_cheap_on_centre_lines():
    d = blank()
    out = render(d, INFO, START, BOUNDS, CELL, {k: 'open' for k, _, _ in edges(BOUNDS, CELL)})
    centre = out[int((1.53 + 1.0) / RES), int((1.53 + 1.0) / RES)]
    corner = out[int((1.1 + 1.0) / RES), int((1.1 + 1.0) / RES)]
    assert centre == 0 and corner > centre


def test_rotated_start():
    # the same course seen from a start yawed 90 deg: labels the same
    d = blank()
    outline(d)
    wall(d, 0, 1.02, 1.02, 1.02)
    lab = EdgeLabels()
    # facing +y from (0.51, 0.51): u along +y, v towards -x; cell (0,0) is the start cell
    start = (0.51, 0.51, math.pi / 2)
    bounds = (-0.51, 2.55, -4.59, 0.51)
    build(d, INFO, start, bounds, CELL, lab)
    # map y 1.02 = u 0.51 = 'u' edge index 1; map x 0..1.02 = v 0.51..-0.51 = column 4
    assert lab.label[('u', 1, 4)] == 'wall'


def _rect(x0, y0, x1, y1, sp=0.05):
    xs, ys = np.meshgrid(np.arange(x0, x1, sp), np.arange(y0, y1, sp))
    return np.stack([xs.ravel(), ys.ravel()], axis=1)


def test_obstacle_fills_its_cell_not_the_next():
    from lite3_navigation.grid_costmap import obstacle_cells
    # a tile in cell (1, 1) (map x 1.02-2.04, y 1.02-2.04) whose padded footprint spills 0.15 m
    # into cell (0, 1) (x 0-1.02)
    pts = _rect(0.87, 1.02, 2.04, 2.04)
    assert obstacle_cells(pts, START, BOUNDS, CELL) == {(1, 1)}
    d = blank()
    out = render(d, INFO, START, BOUNDS, CELL, {}, None, obstacles={(1, 1)})
    assert out[int((1.5 + 1.0) / RES), int((1.5 + 1.0) / RES)] == 100
    assert out[int((1.5 + 1.0) / RES), int((0.95 + 1.0) / RES)] < 100    # spill not drawn
    assert out[int((1.5 + 1.0) / RES), int((1.07 + 1.0) / RES)] < 100    # inset from the edge


def test_obstacle_cell_under_the_dog_not_drawn():
    d = blank()
    out = render(d, INFO, START, BOUNDS, CELL, {}, robot=(1.5, 1.5), obstacles={(1, 1)})
    assert out[int((1.8 + 1.0) / RES), int((1.8 + 1.0) / RES)] < 100


def test_live_cells_from_the_local_costmap():
    from lite3_navigation.grid_costmap import LiveCells
    # a 4 x 4 m local costmap in odom = map, origin (0.5, 0.0): a box filling cell (1, 1)
    # (x 1.02-2.04, y 1.02-2.04) and a wall line on the edge y = 1.02 under cell (1, 0)
    cost = np.zeros((80, 80), dtype=np.int16)
    cinfo = (0.05, 0.5, 0.0)

    def mark(x0, y0, x1, y1):
        cost[int((y0 - 0.0) / 0.05):int((y1 - 0.0) / 0.05),
             int((x0 - 0.5) / 0.05):int((x1 - 0.5) / 0.05)] = 100
    mark(1.10, 1.10, 1.95, 1.95)
    mark(1.02, 0.98, 2.04, 1.06)
    live = LiveCells()
    cells = live.update(cost, cinfo, (0.0, 0.0, 0.0), START, BOUNDS, CELL)
    assert cells == {(1, 1)}
    cost[:] = 0
    for _ in range(1):
        cells = live.update(cost, cinfo, (0.0, 0.0, 0.0), START, BOUNDS, CELL)
    assert cells == set()


def test_live_noise_is_not_a_cell():
    from lite3_navigation.grid_costmap import LiveCells
    cost = np.zeros((80, 80), dtype=np.int16)
    rng = np.random.default_rng(1)
    cost[rng.random((80, 80)) < 0.10] = 100       # 10% speckle everywhere
    live = LiveCells()
    assert live.update(cost, (0.05, 0.5, 0.0), (0.0, 0.0, 0.0), START, BOUNDS, CELL) == set()
