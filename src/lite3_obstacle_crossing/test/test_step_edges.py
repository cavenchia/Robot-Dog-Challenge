"""Measured box edges for the back-off / side-step guard (caven 2026-11-22, box_one test)."""
import math

import numpy as np

from lite3_obstacle_crossing.step_edges import EdgeMap, edge_check, edge_check_back


def plane(x0, x1, y0, y1, z, step=0.02, noise=0.0, rng=None):
    xs, ys = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    zs = np.full(xs.size, z)
    if noise:
        zs = zs + rng.normal(0, noise, xs.size)
    return np.column_stack([xs.ravel(), ys.ravel(), zs])


def wall(x, y0, y1, h=0.55, step=0.02):
    ys, zs = np.meshgrid(np.arange(y0, y1, step), np.arange(0.0, h, step))
    return np.column_stack([np.full(ys.size, x), ys.ravel(), zs.ravel()])


def grid_of(m, robot):
    x0, y0, w, h, data = m.window(robot[:2])
    return (x0, y0, m.res, w, h, data)


def scan(m, pts, robot, z_drift=0.0, times=2):
    p = pts.copy()
    p[:, 2] += z_drift
    for _ in range(times):
        m.update(p, robot[:2])


def test_box_edge_behind_refuses_back_off():
    # the dog on a 20 cm box top (x 0..1), facing +x at x 0.5; the box's back edge at x 0
    m = EdgeMap(-12, -12)
    floor = plane(-2, 3, -2, 2, 0.0)
    floor = floor[~((floor[:, 0] >= 0) & (floor[:, 0] < 1) & (np.abs(floor[:, 1]) < 0.5))]
    pts = np.vstack([floor, plane(0, 1, -0.5, 0.5, 0.20)])
    robot = (0.6, 0.0, 0.0)
    scan(m, pts, robot)
    why = edge_check(grid_of(m, robot), robot, 0.305, 0.2, 'back')
    assert why is not None and 'edge' in why


def test_edge_seen_in_drifted_scans_still_an_edge():
    # z sinks 15 cm between scans: heights are compared within one scan only
    m = EdgeMap(-12, -12)
    floor = plane(-2, 3, -2, 2, 0.0)
    floor = floor[~((floor[:, 0] >= 0) & (floor[:, 0] < 1) & (np.abs(floor[:, 1]) < 0.5))]
    box = plane(0, 1, -0.5, 0.5, 0.20)
    robot = (0.6, 0.0, 0.0)
    scan(m, np.vstack([floor, box]), robot, 0.0, times=1)
    scan(m, np.vstack([floor, box]), robot, -0.15, times=1)
    assert edge_check(grid_of(m, robot), robot, 0.305, 0.2, 'back') is not None


def test_flat_floor_with_walls_is_clear():
    rng = np.random.default_rng(1)
    m = EdgeMap(-12, -12)
    pts = np.vstack([plane(-2, 2, -1.0, 1.0, 0.0, noise=0.01, rng=rng),
                     wall(-1.0, -1.0, 1.0), wall(1.5, -1.0, 1.0)])
    robot = (0.0, 0.0, 0.0)
    scan(m, pts, robot)
    g = grid_of(m, robot)
    assert edge_check(g, robot, 0.305, 0.2, 'back') is None
    assert edge_check(g, robot, 0.305, 0.2, 1) is None
    assert edge_check(g, robot, 0.305, 0.2, -1) is None


def test_unseen_floor_behind_refuses():
    # only the floor ahead was ever seen (the Mid-360 blind zone behind and beside)
    m = EdgeMap(-12, -12)
    robot = (0.0, 0.0, 0.0)
    scan(m, plane(0.3, 3, -1.5, 1.5, 0.0), robot)
    why = edge_check(grid_of(m, robot), robot, 0.305, 0.2, 'back')
    assert why is not None and 'never seen' in why


def test_box_edge_beside_refuses_side_step_but_box_ahead_does_not_refuse_back_off():
    m = EdgeMap(-12, -12)
    floor = plane(-2, 3, -2, 2, 0.0)
    # a box beside the dog on its left, 0.4 m off its side
    floor = floor[~((floor[:, 1] >= 0.6) & (floor[:, 1] < 1.6))]
    pts = np.vstack([floor, plane(-2, 3, 0.6, 1.6, 0.20)])
    robot = (0.0, 0.0, 0.0)
    scan(m, pts, robot)
    assert edge_check(grid_of(m, robot), robot, 0.305, 0.2, 1) is not None
    # a box face right at the nose (pressed against it on the floor): backing away is fine
    m2 = EdgeMap(-12, -12)
    floor = plane(-2, 3, -2, 2, 0.0)
    floor = floor[floor[:, 0] < 0.31]
    pts = np.vstack([floor, plane(0.31, 1.3, -2, 2, 0.20)])
    scan(m2, pts, robot)
    assert edge_check(grid_of(m2, robot), robot, 0.305, 0.2, 'back') is None


def test_floor_outside_the_outline_is_not_seen_clear():
    # the dog's back to the outer wall's gap: floor behind seen, but outside the outline
    m = EdgeMap(-12, -12)
    robot = (0.0, 0.0, 0.0)
    scan(m, plane(-2, 3, -1.5, 1.5, 0.0), robot)
    g = grid_of(m, robot)
    assert edge_check(g, robot, 0.305, 0.2, 'back') is None
    why = edge_check(g, robot, 0.305, 0.2, 'back', inside=lambda X, Y: X > -0.4)
    assert why is not None and 'never seen' in why


def box_scene(m, side_y=0.55):
    """A 20 cm box top x -1..1, y -side_y..0.5; the dog on it facing +x at the origin. Its long
    edge on the left at y = side_y (beside the dog), back edge 1 m behind."""
    floor = plane(-3, 3, -2, 2, 0.0)
    on = (floor[:, 0] >= -1) & (floor[:, 0] < 1) & (floor[:, 1] > -0.5) & (floor[:, 1] < side_y)
    pts = np.vstack([floor[~on], plane(-1, 1, -0.5, side_y, 0.20)])
    scan(m, pts, (0.0, 0.0, 0.0))


def test_frozen_back_off_with_an_edge_beside_is_allowed():
    # local trial 1 on f7d37b2: "a step edge 0.29 m off (-0.02 along, +0.29 beside)" x73
    # (an edge is marked on the flat cells up to 0.15 m either side of the step: the nearest
    # marked cell 0.29 m off is a step about 0.45 m to the side)
    m = EdgeMap(-12, -12)
    box_scene(m, side_y=0.45)
    robot = (0.0, 0.0, 0.0)
    g = grid_of(m, robot)
    assert edge_check(g, robot, 0.305, 0.25, 'back') is not None      # C15 as before
    assert edge_check_back(g, robot, 0.305, 0.25, 0.15) is None        # the one exception


def test_frozen_back_off_never_towards_an_edge_behind():
    m = EdgeMap(-12, -12)
    box_scene(m)
    robot = (-0.40, 0.0, 0.0)          # tail 0.29 m from the back edge at x -1
    assert edge_check_back(grid_of(m, robot), robot, 0.305, 0.25, 0.15) is not None


def test_frozen_back_off_refuses_unseen_floor_behind():
    m = EdgeMap(-12, -12)
    robot = (0.0, 0.0, 0.0)
    scan(m, plane(0.0, 1.0, -0.5, 0.5, 0.20), robot)       # only the floor ahead seen
    assert 'never seen' in edge_check_back(grid_of(m, robot), robot, 0.305, 0.25, 0.15)


def test_frozen_back_off_with_an_edge_marked_024_beside():
    # local trial 1 on 432c81e: "a step edge in the way back (-0.24 along, -0.26 beside)" with
    # the padded 0.25 half width; the body's own 0.20 lets it back off
    m = EdgeMap(-12, -12)
    box_scene(m, side_y=0.40)
    robot = (0.0, 0.0, 0.0)
    g = grid_of(m, robot)
    assert edge_check_back(g, robot, 0.305, 0.25, 0.15) is not None
    assert edge_check_back(g, robot, 0.305, 0.20, 0.15) is None


def test_frozen_back_off_away_from_a_step_under_the_front():
    # front feet up on a step (the stairs' first riser 0.15 m ahead of the centre), nose at a
    # wall: backing off moves away from that edge
    m = EdgeMap(-12, -12)
    floor = plane(-3, 0.15, -2, 2, 0.0)
    step = plane(0.15, 1.0, -0.6, 0.6, 0.15)
    scan(m, np.vstack([floor, step]), (0.0, 0.0, 0.0))
    robot = (0.0, 0.0, 0.0)
    g = grid_of(m, robot)
    assert edge_check(g, robot, 0.305, 0.25, 'back') is not None
    assert edge_check_back(g, robot, 0.305, 0.20, 0.15) is None


def test_walked_floor_counts_as_seen_behind():
    # 3x5_real E tr28 t1: "100% of the floor behind never seen" on the floor just walked over
    m = EdgeMap(-12, -12)
    robot = (0.0, 0.0, 0.0)
    scan(m, plane(0.0, 1.0, -0.5, 0.5, 0.20), robot)       # only the floor ahead seen
    assert 'never seen' in edge_check_back(grid_of(m, robot), robot, 0.305, 0.20, 0.15)
    for x in np.arange(-0.6, 0.01, 0.05):                  # it walked here from 0.6 m back
        m.mark_walked((x, 0.0, 0.0))
    assert edge_check_back(grid_of(m, robot), robot, 0.305, 0.20, 0.15) is None


def ring(x0, x1, y, z0, z1, step=0.01):
    """A thin wall's face hit by one ring of a sparse scan: points in a narrow height band."""
    xs, zs = np.meshgrid(np.arange(x0, x1, step), np.arange(z0, z1, 0.01))
    return np.column_stack([xs.ravel(), np.full(xs.size, y), zs.ravel()])


def test_wall_face_ring_is_not_a_step_edge():
    # 3x5_real E tr29 t1: nose at the dead end's wall, 0.1 m off the side wall; the side wall's
    # face, one ring at 20-23 cm, read as a step edge 0.25 m off and froze every side step
    m = EdgeMap(-12, -12)
    floor = plane(-2, 2, -1.0, 0.30, 0.0)
    for z in (0.20, 0.33, 0.45):
        scan(m, np.vstack([floor, ring(-1.0, 1.0, 0.31, z, z + 0.03)]), (0.0, 0.0, 0.0))
    robot = (0.0, 0.0, 0.0)
    g = grid_of(m, robot)
    assert edge_check(g, robot, 0.305, 0.2, -1) is None
    assert edge_check(g, robot, 0.305, 0.2, 'back') is None


def test_box_with_blocks_on_top_still_an_edge():
    # a block field on a 20 cm box: blocks 10-15 cm on the box top behind the box's edge
    m = EdgeMap(-12, -12)
    floor = plane(-2, 3, -2, 2, 0.0)
    floor = floor[~((floor[:, 0] >= 0) & (floor[:, 0] < 1) & (np.abs(floor[:, 1]) < 0.5))]
    box = plane(0, 1, -0.5, 0.5, 0.20)
    blocks = [plane(x, x + 0.1, y, y + 0.1, 0.20 + hb)
              for k, (x, y) in enumerate([(0.05, -0.4), (0.25, -0.1), (0.45, 0.2), (0.05, 0.25)])
              for hb in [(0.10, 0.15)[k % 2]]]
    pts = np.vstack([floor, box] + blocks)
    robot = (-0.6, 0.0, math.pi)       # on the floor, backing towards the box
    scan(m, pts, robot)
    why = edge_check(grid_of(m, robot), robot, 0.305, 0.2, 'back')
    assert why is not None and 'edge' in why
