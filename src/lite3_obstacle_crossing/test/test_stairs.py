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


def test_default_stairs_runs_the_plan():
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
