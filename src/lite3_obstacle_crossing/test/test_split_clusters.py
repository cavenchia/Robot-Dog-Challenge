"""Side-by-side low obstacles touching (the stairs beside a tile) read as one 1.6-2.05 m face in
7 of 9 3x5_real runs: LITE3_SPLIT_CLUSTERS cuts a long low cluster into ~1 m parts."""
import dataclasses

import numpy as np

from lite3_obstacle_crossing.geometry import DetectorParams, detect_obstacles


def block(x0, x1, y0, y1, z, step=0.02):
    xs, ys = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    return np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, z)])


def scene():
    floor = block(-1.0, 4.0, -2.0, 2.0, 0.0, 0.05)
    keep = ~((floor[:, 0] >= 1.5) & (floor[:, 0] < 2.5) & (np.abs(floor[:, 1]) < 1.0))
    # two touching 1 m wide low obstacles across the dog's way, both with a 0.15 m first step
    # (the stairs and a tile beside them)
    return np.vstack([floor[keep], block(1.5, 2.5, -1.0, 0.0, 0.15),
                      block(1.5, 2.5, 0.0, 1.0, 0.15)])


def test_off_by_default_one_wide_face():
    p = dataclasses.replace(DetectorParams(), split_cell=0.0)
    _, cands = detect_obstacles(scene(), (0.0, 0.0), p)
    assert max(c.face_width for c in cands) > 1.5


def test_split_gives_two_cell_wide_faces():
    p = dataclasses.replace(DetectorParams(), split_cell=1.02)
    _, cands = detect_obstacles(scene(), (0.0, 0.0), p)
    wide = [c for c in cands if c.face_width > 0.6]
    assert len(wide) == 2 and all(c.face_width < 1.2 for c in wide)
