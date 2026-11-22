"""The gap the dog walked out through is remembered (3x5_real tr13 B t2, 2026-11-22)."""
import math
from types import SimpleNamespace

from lite3_obstacle_crossing.explore import Bounds
from lite3_obstacle_crossing.mission_runner import MissionRunner


def test_walk_out_through_far_wall_gap():
    # tr13: start (2.55, 0.51) facing +y, arena x 0..3.06, y 0..5.1, the gap at x 0..1.02
    b = Bounds((2.55, 0.51, math.radians(90.0)), -0.51, 4.59, -0.51, 2.55)
    logs = []
    me = SimpleNamespace(bounds=b, log=logs.append)
    for y in (4.5, 4.7, 4.85, 5.0, 5.15, 5.3, 5.45):
        MissionRunner.track_walk_out(me, (0.5, y, math.pi / 2))
    g = me.walked_gap
    assert abs(g[0] - 0.5) < 0.05 and abs(g[1] - 5.1) < 0.05
    assert abs(g[2]) < 0.1 and abs(g[3] - 1.0) < 0.1
    # walking on round the outside of the left wall changes nothing
    for x in (0.0, -0.5, -1.0):
        MissionRunner.track_walk_out(me, (x, 4.7, math.pi))
    assert abs(me.walked_gap[1] - 5.1) < 0.05


def test_pose_jump_is_not_a_walk_out():
    b = Bounds((2.55, 0.51, math.radians(90.0)), -0.51, 4.59, -0.51, 2.55)
    me = SimpleNamespace(bounds=b, log=lambda *_: None)
    MissionRunner.track_walk_out(me, (1.5, 2.0, 0.0))
    MissionRunner.track_walk_out(me, (-1.5, 2.0, 0.0))
    assert getattr(me, 'walked_gap', None) is None
