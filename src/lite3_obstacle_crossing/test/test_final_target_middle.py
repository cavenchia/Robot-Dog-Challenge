"""final_target moves the stop along the exit wall towards the final cell's middle (549 r367)."""
import math
from types import SimpleNamespace

from lite3_obstacle_crossing.explore import Bounds
from lite3_obstacle_crossing.mission_runner import MissionRunner


def test_final_target_towards_cell_middle():
    # 549-like: start (0.51,0.51) facing +y, 4 columns of 1.02 m, exit in the far (y) wall
    b = Bounds((0.51, 0.51, math.pi / 2), -0.51, 5.61, -3.57, 0.51)
    me = SimpleNamespace(cells=SimpleNamespace(cell=1.02), bounds=b)
    tx, ty = MissionRunner.final_target(me, 1.1, 6.12, 0.0, 1.0)
    assert abs(tx - 1.4) < 1e-6           # 0.3 m towards the middle (1.53)
    assert abs(ty - (6.12 - 0.306)) < 1e-6
    tx, _ = MissionRunner.final_target(me, 1.45, 6.12, 0.0, 1.0)
    assert abs(tx - 1.53) < 1e-6          # within 0.3 m: the middle itself
    tx, _ = MissionRunner.final_target(me, 0.95, 6.12, 0.0, 1.0)
    assert abs(tx - 0.65) < 1e-6          # the cell it is in (0..1.02), not the next one


def test_final_target_gap_point_on_cell_line():
    # 556 r449 H b: start (0.51,0.51) facing +y, exit gap x 1.02-2.04 in the y=6.12 wall,
    # gap point found at its west end (0.95,6.12): the stop goes into the open cell, not col 0
    from nav_msgs.msg import OccupancyGrid
    b = Bounds((0.51, 0.51, math.pi / 2), -0.51, 5.61, -3.57, 0.51)
    res, w, h = 0.05, 100, 140
    data = [0] * (w * h)
    for c in range(w):
        x = (c + 0.5) * res
        if not 1.02 <= x <= 2.04:
            for y in (6.10, 6.15):
                data[int(y / res) * w + c] = 100
    m = OccupancyGrid()
    m.info.resolution, m.info.width, m.info.height = res, w, h
    m.data = data
    me = SimpleNamespace(cells=SimpleNamespace(cell=1.02), bounds=b, map=m)
    tx, ty = MissionRunner.final_target(me, 0.95, 6.12, 0.0, 1.0)
    assert 1.4 < tx < 1.6, tx
    me.map = None
    tx, _ = MissionRunner.final_target(me, 0.95, 6.12, 0.0, 1.0)
    assert abs(tx - 0.65) < 1e-6          # no map: as before
