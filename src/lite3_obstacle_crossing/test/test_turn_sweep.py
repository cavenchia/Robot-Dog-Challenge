"""turn_sweep_clear: a stepped turn on a tile by a wall, checked with the body's swept
rectangle instead of the coarse turning circle (3x5_real local trial on f8d7cd9)."""

import math

import numpy as np

from lite3_obstacle_crossing.explore import Grid, turn_sweep_clear


def corridor(width=1.02, res=0.05):
    """A 3 m x 3 m map, walls along y = 0 and y = width (the corridor runs along x)."""
    n = int(3.0 / res)
    d = np.zeros((n, n), np.int16)
    g = Grid(d, res, -1.5, -0.5)
    for y in (0.0, width):
        i, _ = g.cell(0.0, y)
        d[i, :] = 100
    return g


def test_centred_in_the_corridor_turns_30_deg_clear():
    g = corridor()
    assert turn_sweep_clear(g, 0.0, 0.51, 0.0, math.radians(30), 0.305, 0.19)


def test_pressed_to_one_wall_a_turn_would_hit_it():
    g = corridor()
    # body edge 0.05 m off the wall: any turn swings a corner into it
    assert not turn_sweep_clear(g, 0.0, 0.27, 0.0, math.radians(30), 0.305, 0.19)
    assert not turn_sweep_clear(g, 0.0, 0.27, 0.0, math.radians(-30), 0.305, 0.19)


def test_coarse_circle_refuses_but_the_sweep_allows():
    # 0.33 m off the near wall: inside the old check (robot_length / 2 + 0.03 = 0.335) but a
    # 30 deg turn keeps the corners clear
    g = corridor()
    assert turn_sweep_clear(g, 0.0, 0.37, 0.0, math.radians(30), 0.305, 0.19, margin=0.0)


def test_empty_map_is_clear():
    g = Grid(np.zeros((10, 10), np.int16), 0.05, 0.0, 0.0)
    assert turn_sweep_clear(g, 0.25, 0.25, 0.0, math.pi, 0.305, 0.19)


def test_closer_to_the_wall_only_a_smaller_step_clears():
    g = corridor()
    # 0.32 m from the wall cell's centre: 30 deg swings a corner into it, 10 deg doesn't
    assert not turn_sweep_clear(g, 0.0, 0.345, 0.0, math.radians(30), 0.305, 0.19)
    assert turn_sweep_clear(g, 0.0, 0.345, 0.0, math.radians(10), 0.305, 0.19)
