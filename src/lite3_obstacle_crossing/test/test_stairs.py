"""The STAIRS hook (docs/STAIRS_FUNCTION.md): the default runs the manager's plan, and the
run object's moves go to the manager."""
from types import SimpleNamespace

from lite3_obstacle_crossing.stairs import STAIRS, StairsRun


class FakeManager:
    def __init__(self):
        self.calls = []
        self.p = {'global_frame': 'map', 'odom_frame': 'odom', 'cross_timeout_factor': 3.0,
                  'cross_timeout_extra': 10.0}
        self.current_gait = 'flat_slow'
        self.last_along = 0.42

    def get_logger(self):
        return SimpleNamespace(info=print, warn=print, error=print)

    def run_plan(self, o, plan, gh):
        self.calls.append(('run_plan', o, plan))

    def switch_gait(self, name, gh):
        self.calls.append(('gait', name))
        self.current_gait = name

    def drive_straight(self, d, v, gh, state, timeout, check_tilt):
        self.calls.append(('walk', d, v, round(timeout, 2), check_tilt))

    def robot(self, frame):
        return (1.0, 2.0, 0.0) if frame == 'map' else (0.0, 0.0, 0.0)


def test_default_stairs_runs_the_plan(monkeypatch):
    import lite3_obstacle_crossing.stairs as st
    monkeypatch.setattr(st, 'USE_AI', False)
    monkeypatch.setattr(st, 'USE_MINE', False)
    cm = FakeManager()
    obs = SimpleNamespace(entry_step_height=0.15, depth=0.6)
    STAIRS(StairsRun(cm, None, obs, ['seg']))
    assert cm.calls == [('run_plan', obs, ['seg'])]


def test_run_moves_go_to_the_manager():
    cm = FakeManager()
    run = StairsRun(cm, None, SimpleNamespace(entry_step_height=0.15, depth=0.6), [])
    run.gait('rug_h_step')
    run.gait('rug_h_step')                # already in it: no second switch
    run.walk(1.0, 0.2)
    assert cm.calls == [('gait', 'rug_h_step'), ('walk', 1.0, 0.2, 25.0, True)]
    assert run.pose() == (1.0, 2.0, 0.0) and run.walked() == 0.42
    assert run.first_step_height() == 0.15 and run.depth() == 0.6


class ClimbingManager(FakeManager):
    """Fakes a climb: pitch follows a script of (distance, pitch_deg) as the dog moves."""
    PROFILE = [(0.15, 0), (0.55, 20), (0.85, 0), (1.05, -20), (1.5, 0)]

    def __init__(self, roll_deg=0.0):
        super().__init__()
        self.x, self.roll = 0.0, roll_deg

    def send_vel(self, vx=0.0, vy=0.0, wz=0.0):
        self.x += vx * 0.5        # big steps so the test is quick
        self.calls.append(('vel', round(vx, 3)))

    def check_cancel(self, gh):
        pass

    def hold(self, s, gh):
        self.calls.append(('hold', s))

    def set_state(self, name, gh, progress):
        self.calls.append(('state', name))

    @property
    def tilt(self):
        import math
        pitch = next(p for d, p in self.PROFILE if self.x <= d) if self.x <= 1.5 else 0
        return (math.radians(self.roll), math.radians(pitch))

    def robot(self, frame):
        return (self.x, 0.0, 0.0)


def test_iyaad_stairs_goes_up_pauses_and_comes_down(monkeypatch):
    import lite3_obstacle_crossing.stairs as st
    monkeypatch.setattr(st, 'USE_AI', False)
    clock = [0.0]
    monkeypatch.setattr(st.time, 'sleep', lambda s: clock.__setitem__(0, clock[0] + s))
    monkeypatch.setattr(st.time, 'time', lambda: clock[0])
    monkeypatch.setattr(st, 'TOP_PAUSE', 1.5)
    cm = ClimbingManager()
    STAIRS(StairsRun(cm, None, SimpleNamespace(entry_step_height=0.15, depth=0.6), []))
    states = [c[1] for c in cm.calls if c[0] == 'state']
    assert states == ['STAIRS:UP_START', 'STAIRS:UP', 'STAIRS:TOP_PAUSE', 'STAIRS:TOP',
                      'STAIRS:DOWN', 'STAIRS:EXIT']
    assert ('hold', st.TOP_PAUSE) in cm.calls
    assert ('vel', st.DOWN_SPEED) in cm.calls


def test_iyaad_stairs_retries_when_it_rolls_early(monkeypatch):
    import pytest
    import lite3_obstacle_crossing.stairs as st
    monkeypatch.setattr(st, 'USE_AI', False)
    clock = [0.0]
    monkeypatch.setattr(st.time, 'sleep', lambda s: clock.__setitem__(0, clock[0] + s))
    monkeypatch.setattr(st.time, 'time', lambda: clock[0])

    class Retry(Exception):
        pass
    monkeypatch.setattr(st.StairsRun, 'retry', lambda self, why, went=0.0: (_ for _ in ()).throw(Retry(why)))
    cm = ClimbingManager(roll_deg=25)
    cm.hold = lambda s, gh: None
    with pytest.raises(Retry):
        STAIRS(StairsRun(cm, None, SimpleNamespace(entry_step_height=0.15, depth=0.6), []))


def test_ai_stairs_enters_climbs_and_always_leaves_ai(monkeypatch):
    import lite3_obstacle_crossing.stairs as st
    clock = [0.0]
    monkeypatch.setattr(st.time, 'sleep', lambda s: clock.__setitem__(0, clock[0] + s))
    monkeypatch.setattr(st.time, 'time', lambda: clock[0])
    monkeypatch.setattr(st, 'AI_SPEED', 0.5)
    cm = ClimbingManager()
    cm.send_code = lambda code, label: cm.calls.append(('code', code))
    STAIRS(StairsRun(cm, None, SimpleNamespace(entry_step_height=0.15, depth=0.6), []))
    codes = [c[1] for c in cm.calls if c[0] == 'code']
    assert codes == [0x21010528, 0x2101052A, 0x2101052B, 0x21010C03]   # enter, Basic, exit, auto
    assert not any(c[0] == 'gait' for c in cm.calls)                    # no gait switching
    assert cm.current_gait is None
    assert 0x21010529 not in codes                                      # never Jump


def test_ai_stairs_leaves_ai_even_if_it_fails(monkeypatch):
    import pytest
    import lite3_obstacle_crossing.stairs as st
    class Retryable(Exception):
        pass
    monkeypatch.setattr(st.StairsRun, 'retry', lambda self, why, went=0.0: (_ for _ in ()).throw(Retryable(why)))
    clock = [0.0]
    monkeypatch.setattr(st.time, 'sleep', lambda s: clock.__setitem__(0, clock[0] + s))
    monkeypatch.setattr(st.time, 'time', lambda: clock[0])
    cm = ClimbingManager(roll_deg=30.0)
    cm.send_code = lambda code, label: cm.calls.append(('code', code))
    with pytest.raises(Retryable):
        STAIRS(StairsRun(cm, None, SimpleNamespace(entry_step_height=0.15, depth=0.6), []))
    assert 0x2101052B in [c[1] for c in cm.calls if c[0] == 'code']
