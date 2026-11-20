"""A bug inside a step must not end the mission thread: the step runs again, then on_fail."""
from types import SimpleNamespace

import lite3_obstacle_crossing.mission_runner as mr
from lite3_obstacle_crossing.mission_runner import MissionRunner


class Log:
    def __init__(self):
        self.errors = []

    def error(self, s, **_):
        self.errors.append(s)

    warn = info = error


def runner(step, on_fail='skip', crash_retries=3):
    me = SimpleNamespace(
        steps=[{'explore': {}}], on_fail=on_fail, goto_retries=2, cross_retries=1,
        crash_retries=crash_retries, skipped=[], states=[], calls=0,
        override=SimpleNamespace(engaged=False), logger=Log())
    me.get_logger = lambda: me.logger
    me.set_state = me.states.append
    me.stop = lambda: None
    me.sleep = lambda s: None
    me.log = lambda s: None
    me.wait_for_operator = lambda label: 'abort'
    me.step_options = lambda kind, arg: MissionRunner.step_options(me, kind, arg)

    def run_step(kind, arg):
        me.calls += 1
        return step(me.calls)
    me.run_step = run_step
    return me


def test_crash_then_success(monkeypatch):
    monkeypatch.setattr(mr.rclpy, 'ok', lambda: True)

    def step(n):
        if n <= 2:
            raise KeyError('id')
        return True
    me = runner(step)
    assert MissionRunner.run_with_recovery(me, 0, 'explore', {}) is True
    assert me.calls == 3
    assert any(s.startswith('ERROR:') for s in me.states)
    assert any('crashed' in e and 'KeyError' in e for e in me.logger.errors)


def test_crash_every_time_goes_to_on_fail(monkeypatch):
    monkeypatch.setattr(mr.rclpy, 'ok', lambda: True)

    def step(n):
        raise TypeError('bug')
    me = runner(step, on_fail='skip', crash_retries=2)
    assert MissionRunner.run_with_recovery(me, 0, 'explore', {}) is True
    assert me.calls == 3 and me.skipped == [1]
    me = runner(step, on_fail='operator', crash_retries=0)    # operator says abort
    assert MissionRunner.run_with_recovery(me, 0, 'explore', {}) is False


def test_last_stop_still_propagates(monkeypatch):
    monkeypatch.setattr(mr.rclpy, 'ok', lambda: True)

    def step(n):
        raise mr.LastStop()
    me = runner(step)
    try:
        MissionRunner.run_with_recovery(me, 0, 'explore', {})
    except mr.LastStop:
        pass
    else:
        raise AssertionError('LastStop swallowed')
    assert me.calls == 1
