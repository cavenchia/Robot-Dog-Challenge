"""A track with stairs votes and a stairs-high top stays stairs though its averaged step dips
(540 r357/r359 A)."""
from types import SimpleNamespace

import numpy as np

from lite3_obstacle_crossing.obstacle_types import Tracker


def cand(step, inner):
    return SimpleNamespace(entry_xy=np.array([1.0, 4.6]), yaw=0.0, entry_width=0.6,
                           entry_step_height=step, face_width=0.7, depth=0.6, max_height=0.4,
                           inner_height=inner, clearance=0.0)


def run(inner):
    tr = Tracker()
    votes = ['stairs'] * 7 + ['unknown'] * 10
    for k, v in enumerate(votes):
        tr.update([cand(0.07, inner)], [v], 0.1 * k)
    return tr.tracks[0].type


def test_tall_top_keeps_stairs():
    assert run(0.30) == 'stairs'


def test_platform_height_top_does_not():
    assert run(0.20) == 'unknown'


def test_blocks_height_top_does_not():
    # 546's blocks: 0.15 on a 0.1 base
    assert run(0.25) == 'unknown'


def test_curtain_wins_near_tie_with_terrain_cell():
    tr = Tracker()
    votes = ['curtain'] * 9 + ['terrain_cell'] * 11 + ['course_step'] * 4
    for k, v in enumerate(votes):
        tr.update([cand(0.10, 0.10)], [v], 0.1 * k)
    assert tr.tracks[0].type == 'curtain'
