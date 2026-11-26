import math

import numpy as np

from lite3_obstacle_crossing.geometry import Candidate, Rect, grid_snap_candidate

GRID = ((0.0, 0.0, 0.0), (-0.51, 2.55, -0.51, 0.51), 1.02)


def cand(cx, cy, yaw, h=0.15):
    d = np.array([math.cos(yaw), math.sin(yaw)])
    return Candidate(entry_xy=np.array([cx, cy]), direction=d, entry_width=0.5,
                     entry_step_height=0.12, face_width=0.6, depth=0.4, max_height=h,
                     footprint=Rect(center=np.array([cx + 0.2, cy]),
                                    axes=np.array([d, [-d[1], d[0]]]),
                                    half=np.array([0.2, 0.3])),
                     num_points=100)


def test_side_on_tile_snaps_to_the_cell_edge_facing_the_dog():
    # box_0434: unknown (1.16,-0.12) yaw -83 from a dog at the start
    out = grid_snap_candidate(cand(1.0, -0.12, math.radians(-83)), GRID, (0.0, 0.0))
    assert np.allclose(out.entry_xy, [0.51, 0.0], atol=1e-6)
    assert abs(math.degrees(out.yaw)) < 1e-6
    assert out.face_width == out.depth == 1.02


def test_split_halves_get_one_entry():
    a = grid_snap_candidate(cand(1.13, -0.27, math.radians(-88)), GRID, (0.0, 0.0))
    b = grid_snap_candidate(cand(1.07, 0.26, math.radians(-1)), GRID, (0.0, 0.0))
    assert np.allclose(a.entry_xy, b.entry_xy) and abs(a.yaw - b.yaw) < 1e-9


def test_tall_or_own_cell_left_alone():
    c = cand(1.0, 0.0, 0.0, h=0.6)
    assert grid_snap_candidate(c, GRID, (0.0, 0.0)) is c
    c = cand(0.1, 0.0, 0.0)
    assert grid_snap_candidate(c, GRID, (0.0, 0.0)) is c


def test_far_half_snaps_by_its_near_part():
    # box_0512: the tile's far half, its centre past the cell line at u 1.53
    c = cand(1.40, 0.0, 0.0)
    c.footprint = Rect(center=np.array([1.65, 0.0]), axes=np.array([[1.0, 0.0], [0.0, 1.0]]),
                       half=np.array([0.25, 0.3]))
    out = grid_snap_candidate(c, GRID, (0.0, 0.0))
    assert np.allclose(out.entry_xy, [0.51, 0.0], atol=1e-6)


def test_side_face_just_past_the_outline_snaps_in():
    c = cand(1.0, -0.45, math.radians(-88))
    c.footprint = Rect(center=np.array([1.0, -0.56]), axes=np.array([[1.0, 0.0], [0.0, 1.0]]),
                       half=np.array([0.3, 0.04]))
    out = grid_snap_candidate(c, GRID, (0.0, 0.0))
    assert np.allclose(out.entry_xy, [0.51, 0.0], atol=1e-6)


def test_corner_near_part_does_not_pull_into_the_cell_beyond():
    # real dog full2: tile centred in cell (1, -1), its footprint reaching just past the line at
    # u 1.53, seen diagonally from (2.0, 0.0): the near corner lies past the line, the centre not
    grid = ((0.0, 0.0, 0.0), (-0.51, 4.59, -2.55, 0.51), 1.02)
    c = cand(1.0, -0.6, math.radians(-90))
    c.footprint = Rect(center=np.array([1.15, -1.0]), axes=np.array([[1.0, 0.0], [0.0, 1.0]]),
                       half=np.array([0.45, 0.45]))
    out = grid_snap_candidate(c, grid, (2.3, 0.0))
    # the row-1 middle cell (centre (1.02, -1.02)), entered from the side facing the dog
    assert np.allclose(out.footprint.center, [1.02, -1.02], atol=1e-6)
