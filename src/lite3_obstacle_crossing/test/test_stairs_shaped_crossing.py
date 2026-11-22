"""The real stairs crossed under another label count as the stairs for the exit (3x5_real sp1
D n_711, D s_711): a stairs-wide face with rail-high sides and a +0.15 m rise."""
import types

from lite3_obstacle_crossing.mission_runner import MissionRunner


def track(tid, typ, x, y, w, h, confirmed=True):
    pose = types.SimpleNamespace(position=types.SimpleNamespace(x=x, y=y, z=0.0),
                                 orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))
    return types.SimpleNamespace(id=tid, type=typ, entry_pose=pose, face_width=w, max_height=h,
                                 confirmed=confirmed, crossed=False)


def runner(*tracks):
    m = MissionRunner.__new__(MissionRunner)
    m.obstacles = types.SimpleNamespace(obstacles=list(tracks))
    return m


def test_stairs_under_another_label():
    o = track(19, 'terrain_triangles', 2.62, 3.15, 0.82, 0.63)
    assert runner(o).stairs_shaped_crossing(o)


def test_wide_box_or_blocks_or_curtain_tile_is_not():
    box = track(1, 'terrain_triangles', 1.29, 0.74, 1.81, 0.62)
    assert not runner(box).stairs_shaped_crossing(box)
    blocks = track(33, 'terrain_blocks', 1.03, 3.14, 0.90, 0.80)
    assert not runner(blocks).stairs_shaped_crossing(blocks)
    tile = track(8, 'terrain_cell', 1.5, 2.0, 0.9, 0.70)
    cur = track(2, 'curtain', 1.5, 1.5, 0.9, 1.1)
    assert not runner(tile, cur).stairs_shaped_crossing(tile)
    low = track(9, 'terrain_cell', 1.5, 2.0, 0.9, 0.30)
    assert not runner(low).stairs_shaped_crossing(low)
