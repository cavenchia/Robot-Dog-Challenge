"""Frontier targets on an occupancy grid (no ROS)."""

import math

import numpy as np

from lite3_obstacle_crossing.explore import (Bounds, Grid, crosses_through_gap, find_frontiers,
                                             path_inside, path_length)


def room(res=0.05):
    """6 x 4 m map: a known 4 x 4 m room (walls round it) with a 1 m doorway in its right wall;
    everything right of the room is unknown."""
    W, H = int(6 / res), int(4 / res)
    d = np.full((H, W), -1, dtype=np.int16)
    d[:, :int(4 / res)] = 0
    d[0, :int(4 / res)] = 100
    d[-1, :int(4 / res)] = 100
    d[:, 0] = 100
    wall = int(4 / res) - 1
    d[:, wall] = 100
    door = slice(int(1.5 / res), int(2.5 / res))
    d[door, wall] = 0
    return Grid(d, res, 0.0, 0.0)


def test_doorway_is_the_only_frontier():
    fr = find_frontiers(room())
    assert len(fr) == 1
    f = fr[0]
    assert abs(f.centroid[0] - 4.0) < 0.1 and abs(f.centroid[1] - 2.0) < 0.1
    assert 0.8 < f.size < 1.2
    # goal keeps clear of the door frame and faces out through the door
    assert f.goal is not None and abs(f.goal[1] - 2.0) < 0.3
    assert abs(math.atan2(math.sin(f.facing), math.cos(f.facing))) < math.radians(30)


def test_narrow_slit_has_no_goal_or_is_dropped():
    g = room()
    wall = int(4 / g.res) - 1
    g.data[:, wall] = 100
    g.data[int(2.0 / g.res):int(2.1 / g.res), wall] = 0      # 10 cm slit
    for f in find_frontiers(g):
        assert f.goal is None or f.size < 0.3


def test_bounds_in_start_frame():
    b = Bounds(start=(1.0, 1.0, math.pi / 2), xmin=-1.0, xmax=7.0, ymin=-5.0, ymax=1.0)
    assert b.inside(1.0, 7.5)            # 6.5 m ahead
    assert not b.inside(1.0, 8.5)        # past the far wall
    assert not b.inside(-0.5, 1.0)       # 1.5 m to the left
    ox, oy = b.outward(1.0, 7.9)
    assert abs(ox) < 1e-9 and oy > 0.99
    assert path_inside([(1.0, 1.0), (2.0, 4.0)], b)
    assert not path_inside([(1.0, 1.0), (1.0, 9.0)], b)


def test_path_length():
    assert path_length([(0, 0), (3, 4), (3, 5)]) == 6.0


def test_exit_only_through_a_seen_gap():
    g = room()
    res = g.res
    # the floor seen through the doorway, 1 m beyond it
    g.data[int(1.5 / res):int(2.5 / res), int(4 / res):int(5 / res)] = 0
    b = Bounds((0.0, 0.0, 0.0), 0.0, 4.0, 0.0, 4.0)
    through = [(2.0, 2.0), (3.0, 2.0), (3.9, 2.0), (4.1, 2.0), (4.6, 2.0)]
    assert crosses_through_gap(through, b, g)
    # out over the right wall where nothing was seen (plan through unknown space)
    over = [(2.0, 3.5), (3.9, 3.5), (4.1, 3.5), (4.6, 3.5)]
    assert not crosses_through_gap(over, b, g)
    # never leaves the bounds
    assert not crosses_through_gap([(1.0, 1.0), (2.0, 2.0)], b, g)
