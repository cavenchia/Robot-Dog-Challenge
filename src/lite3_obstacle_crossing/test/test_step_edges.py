"""Measured box edges for the back-off / side-step guard (caven 2026-11-22, box_one test)."""
import math

import numpy as np

from lite3_obstacle_crossing.step_edges import EdgeMap, edge_check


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
