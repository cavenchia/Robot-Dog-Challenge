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


def _typed(votes, step=0.14):
    tr = Tracker()
    for k, v in enumerate(votes):
        tr.update([cand(step, 0.30)], [v], 0.1 * k)
    return tr.tracks[0].type


def test_stairs_win_near_tie_with_terrain_cell():
    # 542 r383 B: the real stairs stayed terrain_cell next to the dog for 86 s
    assert _typed(['terrain_cell'] * 12 + ['stairs'] * 10) == 'stairs'


def test_few_stairs_votes_stay_terrain_cell():
    assert _typed(['terrain_cell'] * 20 + ['stairs'] * 6) == 'terrain_cell'


def test_near_tie_needs_stairs_high_top():
    tr = Tracker()
    for k, v in enumerate(['terrain_cell'] * 12 + ['stairs'] * 10):
        tr.update([cand(0.14, 0.20)], [v], 0.1 * k)
    assert tr.tracks[0].type == 'terrain_cell'


def test_curtain_wins_on_recent_looks():
    # 558: the platform edge first, the cloth after: {cell 49, curtain 20}
    tr = Tracker()
    votes = ['terrain_cell'] * 40 + ['curtain', 'curtain', 'terrain_cell'] * 9 + ['curtain'] * 2
    for k, v in enumerate(votes):
        tr.update([cand(0.10, 0.10)], [v], 0.1 * k)
    assert tr.tracks[0].type == 'curtain'
    # a few curtain looks in a long terrain run stay terrain
    tr = Tracker()
    votes = ['terrain_cell'] * 40 + ['curtain', 'terrain_cell', 'terrain_cell'] * 10
    for k, v in enumerate(votes):
        tr.update([cand(0.10, 0.10)], [v], 0.1 * k)
    assert tr.tracks[0].type == 'terrain_cell'


def test_curtain_voted_track_not_inherited_crossed():
    from lite3_obstacle_crossing.obstacle_types import distinct_as
    from types import SimpleNamespace
    assert distinct_as(SimpleNamespace(type='terrain_cell',
                                       type_votes={'terrain_cell': 35, 'curtain': 10})) == 'curtain'
    assert distinct_as(SimpleNamespace(type='terrain_cell', type_votes={'terrain_cell': 35})) is None
    assert distinct_as(SimpleNamespace(type='stairs', type_votes={})) == 'stairs'


def test_depth_snapshot_votes_weigh_more():
    # depth snapshot mode: 3 depth clouds at a cell stop against 12 LiDAR terrain_cell votes
    tr = Tracker()
    for k in range(12):
        tr.update([cand(0.14, 0.30)], ['terrain_cell'], 0.1 * k)
    assert tr.tracks[0].type == 'terrain_cell'
    for k in range(3):
        tr.update([cand(0.14, 0.30)], ["stairs"], 2.0 + 0.1 * k, weight=3, snap=True)
    assert tr.tracks[0].type_votes['stairs'] == 9
    assert tr.tracks[0].type == 'stairs'
    assert tr.tracks[0].observations == 15


def test_one_snapshot_vote_does_not_decide():
    tr = Tracker()
    for k in range(12):
        tr.update([cand(0.14, 0.30)], ['terrain_cell'], 0.1 * k)
    tr.update([cand(0.14, 0.30)], ['stairs'], 2.0, snap=True)
    assert tr.tracks[0].type == 'terrain_cell'
