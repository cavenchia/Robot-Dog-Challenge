"""terrain_profile: plan trimming, speed floor, and the retry loop on a fake run (no ROS)."""
import math
import sys
import types

import pytest

from lite3_obstacle_crossing.obstacle_types import Segment, TERRAIN_MIN_SPEED
from lite3_obstacle_crossing import terrain_profile as tp


def test_trim_and_speed():
    plan = [Segment('rug_general', 0.5, 0.15), Segment('rug_general', 1.0, 0.25)]
    assert [s.distance for s in tp.trim_plan(plan, 0.2)] == pytest.approx([0.3, 1.0])
    assert [s.distance for s in tp.trim_plan(plan, 0.7)] == pytest.approx([0.8])
    assert tp.trim_plan(plan, 2.0) == []
    sp = tp.speed_plan(plan, 0.20)
    assert [s.speed for s in sp] == pytest.approx([0.20, 0.25])
    assert all(p.speed >= TERRAIN_MIN_SPEED for p in (tp.profile_for(k) for k in
               ('terrain_cell', 'terrain_blocks', 'terrain_triangles', 'other')))


def test_enabled(monkeypatch):
    monkeypatch.delenv('LITE3_TERRAIN_PROFILE', raising=False)
    assert not tp.enabled()
    monkeypatch.setenv('LITE3_TERRAIN_PROFILE', 'climb')
    assert tp.enabled()


class Retryable(Exception):
    def __init__(self, msg, backout=0.0):
        super().__init__(msg)
        self.backout = backout


class FakeCM:
    p = {"backout_max_dist": 0.6}
    def __init__(self, stalls, risen):
        self.stalls, self.risen = list(stalls), risen
        self.calls, self.backs = [], []
        self.last_along = 0.0
        self.last_prof = types.SimpleNamespace(peak_pitch=0.2, peak_roll=0.0)

    def run_plan(self, o, plan, gh, keep_z0=False, retry_far=False):
        self.calls.append((sum(s.distance for s in plan), keep_z0, self.force_climb_profile))
        if self.stalls:
            raise Retryable('stalled', self.stalls.pop(0))

    def drive_straight(self, d, v, gh, state, timeout, tilt, reverse=False):
        assert reverse and v >= TERRAIN_MIN_SPEED
        self.backs.append(d)

    def below_box(self):
        return not self.risen

    def rise(self):
        return 0.15 if self.risen else 0.0

    def on_box(self):
        return self.risen


class FakeRun:
    def __init__(self, cm):
        self.cm, self.gh = cm, None
        self.obstacle = types.SimpleNamespace(id=3)
        self.plan = [Segment('rug_general', 1.6, 0.2)]
        self.log = types.SimpleNamespace(info=print, warn=print)

    def kind(self):
        return 'terrain_cell'

    def stop(self, s=0.0):
        pass

    def odom_pose(self):
        return (0.0, 0.0, 0.0)

    def tilt(self):
        return (0.0, 0.0)


@pytest.fixture
def fake_cm_module(monkeypatch):
    mod = types.ModuleType('lite3_obstacle_crossing.crossing_manager')
    mod.Retryable = Retryable
    mod.Aborted = Exception
    monkeypatch.setitem(sys.modules, 'lite3_obstacle_crossing.crossing_manager', mod)
    monkeypatch.setattr(tp, 'SETTLE_TIMEOUT_S', 0.0)


def test_retry_backs_up_at_the_face(fake_cm_module):
    cm = FakeCM([0.5, 0.3], risen=False)
    tp.profile_terrain(FakeRun(cm))
    assert len(cm.calls) == 3 and cm.backs == pytest.approx([0.10, 0.10])
    # 1.6, then 1.6-0.5+0.1, then 1.2-0.3+0.1
    assert [c[0] for c in cm.calls] == pytest.approx([1.6, 1.2, 1.0])
    assert [c[1] for c in cm.calls] == [False, True, True]
    assert all(c[2] for c in cm.calls) and cm.force_climb_profile is False


def test_no_back_up_when_risen(fake_cm_module):
    cm = FakeCM([0.9], risen=True)
    tp.profile_terrain(FakeRun(cm))
    assert cm.backs == [] and [c[0] for c in cm.calls] == pytest.approx([1.6, 0.7])


def test_budget_hands_back(fake_cm_module, monkeypatch):
    monkeypatch.setenv('LITE3_PROFILE_RETRY_S', '-1')
    monkeypatch.setattr(tp, '_f', lambda n, d: 1e-9)
    cm = FakeCM([0.4], risen=False)
    with pytest.raises(Retryable):
        tp.profile_terrain(FakeRun(cm))


def test_no_retry_into_a_wall(fake_cm_module):
    cm = FakeCM([0.15, 0.15], risen=False)
    cm.last_prof = types.SimpleNamespace(peak_pitch=0.0, peak_roll=0.0)
    with pytest.raises(Retryable):
        tp.profile_terrain(FakeRun(cm))
    assert len(cm.calls) == 1 and cm.backs == []
