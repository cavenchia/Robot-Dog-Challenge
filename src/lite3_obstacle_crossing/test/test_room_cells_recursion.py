"""room_cells -> edge_seen_open -> cell_open_to -> room_cells must not recurse (real dog 26 Nov:
RecursionError on every hand-back once scene room cells existed)."""
import math
from types import SimpleNamespace

from lite3_obstacle_crossing.explore import Bounds, CellMap
from lite3_obstacle_crossing.mission_runner import MissionRunner


class Me(SimpleNamespace):
    pass


def test_room_cells_with_scene_rooms_does_not_recurse():
    me = Me()
    me.cells = CellMap(Bounds((0.0, 0.0, 0.0), -0.51, 4.59, -2.55, 0.51), 1.02)
    me.scene_room_xy = {(2.04, 0.0), (4.08, -1.02)}
    me.start_pose_raw = (0.0, 0.0, 0.0)
    me.obstacles = None
    me.items = {}
    me.log = lambda *a, **k: None
    me.lidar_room_cells = lambda: set()
    me.room_cells = lambda: MissionRunner.room_cells(me)
    me._room_cells = lambda: MissionRunner._room_cells(me)
    calls = []

    def edge_seen_open(a, b):
        # the real chain: cell_open_to checks `a in self.room_cells()`
        calls.append((a, b))
        return a in me.room_cells() and False
    me.edge_seen_open = edge_seen_open
    out = MissionRunner.room_cells(me)
    assert calls, 'the dead-end count ran'
    assert me.cells.of(2.04, 0.0) in out
    assert not math.isnan(len(out))
