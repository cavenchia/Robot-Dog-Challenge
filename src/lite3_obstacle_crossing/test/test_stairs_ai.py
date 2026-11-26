"""AI-gait STAIRS (stairs.py): only on a real stairs track, only with stairs_ai on, and Exit AI
on every way out. The manager is faked; the dog walks a 1-D stairs profile."""
import math
from types import SimpleNamespace

import pytest

from lite3_obstacle_crossing import stairs as S
from lite3_obstacle_crossing.stairs import STAIRS, StairsRun


class Abort(Exception):
    pass


class Retry(Exception):
    pass


def profile(x):
    """Pitch (deg) along the walk: 0.45 m floor, up, top, down, floor."""
    if 0.45 <= x < 0.95:
        return 15.0
    if 1.2 <= x < 1.7:
        return -15.0
    return 0.0


class FakeManager:
    def __init__(self, stairs_ai=True, pitch=profile, cancel_at=None):
        self.p = {'global_frame': 'map', 'odom_frame': 'odom', 'stairs_ai': stairs_ai,
                  'stairs_ai_speed': 0.12, 'cross_timeout_factor': 3.0,
                  'cross_timeout_extra': 10.0}
        self.calls = []
        self.x = 0.0
        self.pitch = pitch
        self.cancel_at = cancel_at
        self.in_ai = False
        self.current_gait = 'flat_slow'
        self.planned_type = 'stairs'
        self.tilt = (0.0, 0.0)
        self.config = SimpleNamespace(type_by_name=lambda n: SimpleNamespace(
            entry_step_height=(0.13, 0.18), inner_height=(0.19, 0.33)))
        self.live = None
        self.guard = None
        self.guard_off_at = None

    def get_logger(self):
        return SimpleNamespace(info=lambda *a: None, warn=lambda *a: None,
                               error=lambda *a: None)

    def track_by_id(self, i):
        return self.live

    def robot(self, frame):
        return (self.x, 0.0, 0.0)

    def run_plan(self, o, plan, gh):
        self.calls.append('run_plan')

    def enter_ai(self, gh):
        self.calls.append('enter_ai')
        self.in_ai = True

    def exit_ai(self, reason=''):
        if self.in_ai:
            self.calls.append('exit_ai')
            self.ai_exit_x = self.x
        self.in_ai = False
        return True

    def set_ai_guard(self, max_m, max_s):
        self.guard = max_m

    def check_cancel(self, gh):
        if self.cancel_at is not None and self.x >= self.cancel_at:
            raise Abort('cancelled')

    def send_vel(self, vx=0.0, vy=0.0, wz=0.0):
        self.x += vx / S.RATE
        self.max_x = self.x
        if self.in_ai is False and vx > 0 and 'enter_ai' in self.calls:
            self.calls.append('moved outside AI')
        self.tilt = (0.0, math.radians(self.pitch(self.x)))
        if self.guard_off_at is not None and self.x >= self.guard_off_at and self.in_ai:
            self.exit_ai('guard')      # the manager's guard timer, between two commands

    def hold(self, s, gh):
        self.send_vel()

    def set_state(self, *a, **k):
        pass


class Run(StairsRun):
    def tilt(self):
        return self.cm.tilt

    def retry(self, why, went_in=0.0):
        raise Retry(why)

    def abort(self, why):
        raise Abort(why)


@pytest.fixture(autouse=True)
def no_sleep(monkeypatch):
    monkeypatch.setattr(S.time, 'sleep', lambda s: None)


def stairs_track(**kw):
    entry = SimpleNamespace(position=SimpleNamespace(x=0.45, y=0.0, z=0.0),
                            orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))
    d = dict(id=7, type='stairs', entry_step_height=0.15, depth=0.6, max_height=0.6,
             confirmed=True, entry_pose=entry)
    d.update(kw)
    return SimpleNamespace(**d)


def test_off_by_default_runs_the_plan():
    cm = FakeManager(stairs_ai=False)
    STAIRS(Run(cm, None, stairs_track(), []))
    assert cm.calls == ['run_plan']


def test_ai_crosses_and_exits_in_the_next_cell():
    cm = FakeManager()
    STAIRS(Run(cm, None, stairs_track(), []))
    assert cm.calls == ['enter_ai', 'exit_ai']
    # down ends at 1.7 m, +0.5 m exit walk; within 0.45 + 2 cells of the AI start
    assert 2.1 < cm.ai_exit_x <= S.AI_MAX_TOTAL_M + 0.01
    assert not cm.in_ai


@pytest.mark.parametrize('kw,planned,live', [
    ({'type': 'terrain_triangles'}, 'stairs', None),
    ({}, 'terrain_triangles', None),                     # planned as something else
    ({}, 'stairs', SimpleNamespace(type='terrain_blocks')),   # relabelled since
])
def test_not_stairs_crossed_as_what_it_is(kw, planned, live):
    cm = FakeManager()
    cm.planned_type = planned
    cm.live = live
    STAIRS(Run(cm, None, stairs_track(**kw), []))
    assert cm.calls == ['run_plan']


@pytest.mark.parametrize('kw,exc', [
    ({'entry_step_height': 0.06}, Abort),     # a terrain cell's edge (range 0.08-0.28 since 26 Nov)
    ({'entry_step_height': 0.30}, Abort),
    ({'max_height': 0.12}, Abort),            # no stairs top
    ({'confirmed': False}, Retry),            # line up again, maybe confirmed by then
])
def test_stairs_label_failing_checks_no_h_step(kw, exc):
    # caven 2026-11-21: with AI on there is no H-Step stairs crossing
    cm = FakeManager()
    with pytest.raises(exc):
        STAIRS(Run(cm, None, stairs_track(**kw), []))
    assert cm.calls == []


def test_not_level_never_enters_ai():
    cm = FakeManager()
    cm.tilt = (0.0, math.radians(8.0))
    with pytest.raises(Retry):
        STAIRS(Run(cm, None, stairs_track(), []))
    assert 'enter_ai' not in cm.calls


def test_no_climb_exits_ai_and_aborts():
    cm = FakeManager(pitch=lambda x: 0.0)
    with pytest.raises(Abort):
        STAIRS(Run(cm, None, stairs_track(), []))
    assert cm.calls == ['enter_ai', 'exit_ai']
    assert cm.ai_exit_x <= S.AI_FIND_CLIMB_M + 0.05


def test_cancel_on_the_stairs_still_exits_ai():
    cm = FakeManager(cancel_at=0.7)
    with pytest.raises(Abort):
        STAIRS(Run(cm, None, stairs_track(), []))
    assert cm.calls == ['enter_ai', 'exit_ai'] and not cm.in_ai


def test_never_walks_past_the_cap_in_ai():
    # pitch never levels after the climb: the distance cap ends AI
    cm = FakeManager(pitch=lambda x: 15.0 if x > 0.45 else 0.0)
    STAIRS(Run(cm, None, stairs_track(), []))
    assert cm.calls == ['enter_ai', 'exit_ai']
    assert cm.ai_exit_x <= S.AI_MAX_TOTAL_M + 0.05


def test_speed_is_capped():
    cm = FakeManager()
    cm.p['stairs_ai_speed'] = 1.0
    assert S._ai_speed(Run(cm, None, stairs_track(), [])) == S.AI_MAX_SPEED


def test_too_far_from_the_stairs_never_enters_ai():
    cm = FakeManager()
    cm.x = -0.6          # 1.05 m from the first step: more than the 1-cell rule allows
    with pytest.raises(Retry):
        STAIRS(Run(cm, None, stairs_track(), []))
    assert 'enter_ai' not in cm.calls


def test_ai_limit_ends_inside_the_cell_after():
    cm = FakeManager()
    run = Run(cm, None, stairs_track(), [])
    assert S.entry_distance(run) == 0.45
    STAIRS(run)
    # first step at 0.45 m: stairs cell + the cell after end 0.45 + 2.04 m from the start
    assert cm.guard <= 0.45 + 2 * S.CELL_M
    assert cm.ai_exit_x <= 0.45 + 2 * S.CELL_M - 0.05


def test_guard_switching_ai_off_stops_the_walk():
    cm = FakeManager()
    cm.guard_off_at = 0.7         # guard (or an operator) leaves AI on the stairs
    with pytest.raises(Abort):    # under 1 m in: gives up on these stairs
        STAIRS(Run(cm, None, stairs_track(), []))
    assert 'moved outside AI' not in cm.calls
    assert not cm.in_ai


def test_stairs_shaped_other_label_goes_ai():
    # caven 2026-11-25 card "Yes, AI when stairs-shaped": measured stairs shape, any label
    cm = FakeManager()
    cm.planned_type = 'terrain_triangles'
    cm.stairs_shaped_step = lambda o: True
    STAIRS(Run(cm, None, stairs_track(type='terrain_triangles'), []))
    assert cm.calls == ['enter_ai', 'exit_ai']


def test_stairs_shaped_still_needs_the_1_cell_rule():
    cm = FakeManager()
    cm.stairs_shaped_step = lambda o: True
    cm.x = -1.0                     # 1.45 m from the first step
    ok, why = S.ai_label_check(Run(cm, None, stairs_track(type='course_step'), []))
    assert not ok and '1-cell rule' in why
