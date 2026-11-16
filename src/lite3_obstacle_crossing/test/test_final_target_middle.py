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
