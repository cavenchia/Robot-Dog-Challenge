"""Handrail-high track with a stairs-like first step reads stairs under any label (real dog
replay course_1239, 22 Nov: {unknown 22, cell 4, curtain 3, triangles 3, step 2, stairs 1})."""
import math
from types import SimpleNamespace

import numpy as np

from lite3_obstacle_crossing.obstacle_types import Tracker


def cand(step=0.114, maxh=0.67, depth=0.19, clearance=0.0):
    return SimpleNamespace(entry_xy=np.array([2.5, 3.3]), yaw=0.0, entry_width=0.8,
                           entry_step_height=step, face_width=0.87, depth=depth, max_height=maxh,
                           inner_height=0.136, clearance=clearance)


def run(votes, **kw):
    tr = Tracker()
    for k, v in enumerate(votes):
        tr.update([cand(**kw)], [v], 0.1 * k)
    return tr.tracks[0].type


REAL = ['unknown'] * 22 + ['terrain_cell'] * 4 + ['curtain'] * 3 + ['terrain_triangles'] * 3 + \
    ['course_step'] * 2 + ['stairs']


def test_real_stairs_votes_read_stairs():
    assert run(REAL) == 'stairs'


def test_box_tile_height_does_not():
    assert run(REAL, maxh=0.46) != 'stairs'


def test_sim_triangles_sides_do_not():
    assert run(REAL, maxh=0.60) != 'stairs'


def test_no_stairs_vote_at_all_does_not(monkeypatch):
    # (the rail + vote rule alone; under BOX_TILES the stairs-wide rule types it with no vote)
    from lite3_obstacle_crossing import obstacle_types
    monkeypatch.setattr(obstacle_types, 'BOX_TILES', False)
    assert run([v for v in REAL if v != 'stairs']) != 'stairs'


def test_tile_wide_rail_high_track_does_not():
    # a triangles tile on a box, side walls read rail-high, 1.05 m between its walls (E tr12)
    tr = Tracker()
    for k, v in enumerate(REAL):
        c = cand()
        c.face_width = 1.05
        tr.update([c], [v], 0.1 * k)
    assert tr.tracks[0].type != 'stairs'


def test_box_like_step_without_rails_is_not_stairs(monkeypatch):
    import os
    from lite3_obstacle_crossing import obstacle_types
    from lite3_obstacle_crossing.obstacle_types import load_config
    monkeypatch.setattr(obstacle_types, 'BOX_TILES', True)
    cfg = load_config(os.path.join(os.path.dirname(__file__), '..', 'config', 'obstacles.yaml'))
    box = SimpleNamespace(entry_step_height=0.18, face_width=0.85, depth=0.45, max_height=0.42,
                          clearance=0.0, inner_height=0.24)
    assert cfg.classify(box) != 'stairs'
    box.max_height = 0.72          # handrails in view
    assert cfg.classify(box) == 'stairs'


def test_stairs_wide_low_face_under_rails_without_a_vote(monkeypatch):
    from lite3_obstacle_crossing import obstacle_types
    monkeypatch.setattr(obstacle_types, 'BOX_TILES', True)
    votes = ['unknown'] * 30 + ['course_step'] * 6
    tr = Tracker()
    for k, v in enumerate(votes):
        c = cand(step=0.07, maxh=0.72, depth=0.17)
        c.face_width = 0.79
        tr.update([c], [v], 0.1 * k)
    assert tr.tracks[0].type == 'stairs'
    tr = Tracker()
    for k, v in enumerate(votes):
        c = cand(step=0.07, maxh=0.45, depth=0.17)
        c.face_width = 0.79
        tr.update([c], [v], 0.1 * k)
    assert tr.tracks[0].type != 'stairs'


def test_wide_low_face_gets_no_stairs_vote(monkeypatch):
    # 3x5_real trial 1 (6ffe946): stairs 21 at w 1.23, h 0.23, step 0.11
    from types import SimpleNamespace
    import lite3_obstacle_crossing.obstacle_types as ot
    monkeypatch.setattr(ot, 'BOX_TILES', True)
    stairs = SimpleNamespace(name='stairs', matches=lambda c: True, classify_range=9.0)
    me = SimpleNamespace(types=[stairs], stairs_rail_height=0.64, type_by_name=lambda n: None)

    def cand(w):
        return SimpleNamespace(entry_step_height=0.11, max_height=0.23, face_width=w,
                               clearance=0.0)
    assert ot.Config.classify(me, cand(1.23)) == 'unknown'
    assert ot.Config.classify(me, cand(0.90)) == 'stairs'


def test_stairs_with_a_high_first_step_read_as_triangles(monkeypatch):
    # 4x5 sim stairs: terrain_triangles, step 0.20, w 0.78, h 0.70, {unknown 13, triangles 1}
    from lite3_obstacle_crossing import obstacle_types
    monkeypatch.setattr(obstacle_types, 'BOX_TILES', True)
    votes = ['unknown'] * 13 + ['terrain_triangles'] * 6

    def typed(maxh, w=0.78):
        tr = Tracker()
        for k, v in enumerate(votes):
            c = cand(step=0.20, maxh=maxh, depth=0.21)
            c.face_width = w
            tr.update([c], [v], 0.1 * k)
        return tr.tracks[0].type
    assert typed(0.70) == 'stairs'
    assert typed(0.61) != 'stairs'            # a triangles tile's side walls
    assert typed(0.70, w=1.02) != 'stairs'    # tile-wide


def test_diagonal_rail_high_face_is_not_stairs(monkeypatch):
    # 3x5_real trial 1 (c0b6a8e): false stairs 6 at yaw 142 deg, rail-high from a handrail
    # behind a wall
    import math
    from lite3_obstacle_crossing import obstacle_types
    monkeypatch.setattr(obstacle_types, 'BOX_TILES', True)
    votes = ['unknown'] * 13 + ['terrain_triangles'] * 6

    def typed(yaw_deg):
        tr = Tracker()
        for k, v in enumerate(votes):
            c = cand(step=0.20, maxh=0.71, depth=0.21)
            c.face_width = 0.80
            c.yaw = math.radians(yaw_deg)
            tr.update([c], [v], 0.1 * k)
        return tr.tracks[0].type
    assert typed(142.0) != 'stairs'
    assert typed(92.0) == 'stairs'


def test_stairs_read_terrain_cell_on_one_vote(monkeypatch):
    # 3x5_real tr17 t2: 24 terrain_cell w 0.79 h 0.82 step 0.11 {terrain_cell 1, unknown 35}
    from lite3_obstacle_crossing import obstacle_types
    monkeypatch.setattr(obstacle_types, 'BOX_TILES', True)
    tr = Tracker()
    for k, v in enumerate(['terrain_cell'] + ['unknown'] * 35):
        c = cand(step=0.11, maxh=0.82, depth=0.19)
        c.face_width = 0.79
        tr.update([c], [v], 0.1 * k)
    assert tr.tracks[0].type == 'stairs'


def test_blocks_votes_keep_a_rail_high_face_off_the_stairs(monkeypatch):
    # 3x5_real D real_706: the blocks tile beside the curtain post, w 0.80-0.87 h 0.90-0.95,
    # no stairs vote, {unknown 109, terrain_cell 29, terrain_blocks 23} by the end
    from lite3_obstacle_crossing import obstacle_types
    monkeypatch.setattr(obstacle_types, 'BOX_TILES', True)
    votes = ['terrain_cell', 'terrain_blocks'] * 4 + ['unknown'] * 30
    tr = Tracker()
    for k, v in enumerate(votes):
        c = cand(step=0.12, maxh=0.90, depth=0.21)
        c.face_width = 0.85
        tr.update([c], [v], 0.1 * k)
    assert tr.tracks[0].type != 'stairs'


def test_curtain_post_height_is_no_handrail(monkeypatch):
    # 3x5_real D real_708: the pipe tile behind the curtain, w 0.94 step 0.17 h 1.01-1.12,
    # {unknown 54}, typed stairs by the stairs-wide rule
    from lite3_obstacle_crossing import obstacle_types
    monkeypatch.setattr(obstacle_types, 'BOX_TILES', True)
    tr = Tracker()
    for k in range(54):
        c = cand(step=0.17, maxh=1.05, depth=0.12)
        c.face_width = 0.94
        tr.update([c], ['unknown'], 0.1 * k)
    assert tr.tracks[0].type != 'stairs'
    assert run(REAL, maxh=0.95) != 'stairs'


def test_three_stairs_votes_in_two_hundred_is_not_the_stairs(monkeypatch):
    # 3x5_real D real_708b: the pipe tile, {unknown 172, stairs 3, course_step 3, cell 1}, h 0.87
    from lite3_obstacle_crossing import obstacle_types
    monkeypatch.setattr(obstacle_types, 'BOX_TILES', False)     # the rail + vote rule alone
    votes = ['stairs', 'course_step'] * 3 + ['terrain_cell'] + ['unknown'] * 172
    assert run(votes, maxh=0.87, step=0.12, depth=0.12) != 'stairs'


def test_rail_high_face_behind_a_confirmed_curtain_is_not_the_stairs(monkeypatch):
    # real_708b: the pipe tile 0.57 m from curtain 1, w 0.94 h 0.87 (the curtain's posts)
    from lite3_obstacle_crossing import obstacle_types
    monkeypatch.setattr(obstacle_types, 'BOX_TILES', True)
    tr = Tracker()
    for k in range(40):
        tile = cand(step=0.12, maxh=0.87, depth=0.12)
        tile.face_width = 0.94
        cur = cand()
        cur.entry_xy = np.array([2.5 + 0.57, 3.3])
        cur.yaw = math.pi / 2           # its own track, not matched with the tile's
        tr.update([tile, cur], ['unknown', 'curtain'], 0.1 * k)
    curtain = [t for t in tr.tracks if t.type == 'curtain']
    assert curtain and tr.confirmed(curtain[0])
    assert [t for t in tr.tracks if t is not curtain[0]][0].type != 'stairs'
    # and without the curtain a rail-high face (0.80, under 0.84 with no stairs vote) does
    # read stairs (the stairs-wide rule; 0.85 wide: with no stairs vote, over 0.90 is a box)
    tr = Tracker()
    for k in range(40):
        tile = cand(step=0.12, maxh=0.80, depth=0.12)
        tile.face_width = 0.85
        tr.update([tile], ['unknown'], 0.1 * k)
    assert tr.tracks[0].type == 'stairs'


def test_a_hundred_stairs_votes_keep_the_stairs_among_many_unknown():
    # 3x5_real A tr27 t1: the real stairs {unknown 451, stairs 111}, h 0.63, never tried
    votes = (['unknown'] * 4 + ['stairs']) * 111 + ['unknown'] * 7
    assert run(votes, maxh=0.63, step=0.11, depth=0.18) == 'stairs'


def test_wide_box_with_no_stairs_vote_is_not_stairs(monkeypatch):
    # B real_704h #19: triangles box w 0.95 h 0.69 step 0.22 {unknown 55, triangles 5};
    # 702h #12 troughs w 0.91 h 0.72 {unknown 109}
    from lite3_obstacle_crossing import obstacle_types
    monkeypatch.setattr(obstacle_types, 'BOX_TILES', True)
    for w, step, votes in ((0.95, 0.22, ['unknown'] * 55 + ['terrain_triangles'] * 5),
                           (0.91, 0.11, ['unknown'] * 60)):
        tr = Tracker()
        for k, v in enumerate(votes):
            c = cand(step=step, maxh=0.70, depth=0.30)
            c.face_width = w
            tr.update([c], [v], 0.1 * k)
        assert tr.tracks[0].type != 'stairs', w


def test_thin_curtain_glimpse_does_not_veto_the_stairs(monkeypatch):
    # local trial 2 on 96ea64e: '22:curtain h 0.88 x7' 0.55 m from the real stairs
    from lite3_obstacle_crossing import obstacle_types
    monkeypatch.setattr(obstacle_types, 'BOX_TILES', True)
    tr = Tracker()
    for k in range(36):
        st = cand(step=0.14, maxh=0.66, depth=0.22)
        st.face_width = 0.79
        cs, vs = [st], ['unknown']
        if k < 7:
            cur = cand()
            cur.entry_xy = np.array([2.5 + 0.55, 3.3])
            cur.yaw = math.pi / 2
            cs.append(cur)
            vs.append('curtain')
        tr.update(cs, vs, 0.1 * k)
    assert [t for t in tr.tracks if t.type != 'curtain'][0].type == 'stairs'
