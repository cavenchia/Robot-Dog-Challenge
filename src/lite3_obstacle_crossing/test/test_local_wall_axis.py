import math

import numpy as np

from lite3_obstacle_crossing.crossing_manager import local_wall_axis
from lite3_obstacle_crossing.explore import Grid


def _grid(rot_deg):
    res = 0.05
    data = np.zeros((80, 80), dtype=np.int16)
    g = Grid(data, res, -2.0, -2.0)
    a = math.radians(rot_deg)
    for t in np.arange(-1.5, 1.5, 0.01):
        for off in (-0.51, 0.51):
            # two walls along a, one across
            for (u, v) in ((t, off), (off, t)):
                x = math.cos(a) * u - math.sin(a) * v
                y = math.sin(a) * u + math.cos(a) * v
                r, c = g.cell(x, y)
                if 0 <= r < 80 and 0 <= c < 80:
                    data[r, c] = 100
    return g


def test_finds_turned_walls():
    a = local_wall_axis(_grid(7.0), 0.0, 0.0, 0.0)
    assert a is not None and abs(math.degrees(a) - 7.0) <= 1.0


def test_square_walls_keep_start_axes():
    assert local_wall_axis(_grid(0.0), 0.0, 0.0, 0.0) is None


def test_no_walls():
    g = Grid(np.zeros((40, 40), dtype=np.int16), 0.05, -1.0, -1.0)
    assert local_wall_axis(g, 0.0, 0.0, 0.0) is None
