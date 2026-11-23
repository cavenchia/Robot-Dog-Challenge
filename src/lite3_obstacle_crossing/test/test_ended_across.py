"""ended_across on the mission's Obstacle message (entry_pose, no x/y/yaw): d72fea8 crashed
explore after every crossing (E real_708f)."""
import math
from types import SimpleNamespace

from lite3_obstacle_crossing.mission_runner import MissionRunner


def _obs(x, y, yaw, w=0.9):
    q = SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    pose = SimpleNamespace(position=SimpleNamespace(x=x, y=y, z=0.0), orientation=q)
    return SimpleNamespace(entry_pose=pose, face_width=w)


def test_across_along_axis():
    assert MissionRunner.ended_across(None, _obs(1.0, 1.0, 0.0), (1.6, 1.1, 0.0))


def test_sideways_is_not_across():
    assert not MissionRunner.ended_across(None, _obs(1.0, 1.0, 0.0), (1.4, 2.2, 0.0))


def test_behind_is_not_across():
    assert not MissionRunner.ended_across(None, _obs(1.0, 1.0, math.pi / 2), (1.0, 0.8, 0.0))


def test_unknown_end_counts():
    assert MissionRunner.ended_across(None, _obs(0, 0, 0), None)


def test_track_refit_but_walked_along_axis_from_start():
    # E real_717j: entry re-fit to the top step; the dog went 1.1 m along the axis
    o = _obs(2.44, 4.43, math.pi / 2)
    assert MissionRunner.ended_across(None, o, (2.40, 4.61, 0.0), (2.45, 3.5, 0.0))


def test_sideways_from_start_not_across():
    o = _obs(1.0, 1.0, 0.0)
    assert not MissionRunner.ended_across(None, o, (1.2, 2.2, 0.0), (0.4, 1.0, 0.0))
