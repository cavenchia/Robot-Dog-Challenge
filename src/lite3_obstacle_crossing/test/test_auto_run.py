import pytest

from lite3_obstacle_crossing import auto_run as ar
from lite3_obstacle_crossing import custom_code as cc


def make(kind, **dog_kw):
    dog = ar.SimDog(**dog_kw)
    typ = ar.KIND_TO_TYPE[kind]
    run = ar.AutoRun(dog, typ, ar.build_plan(typ, 0.45, ar.DEFAULTS), log=ar.PrintLog(lambda m: None))
    return dog, run


@pytest.mark.parametrize('kind', ['troughs', 'triangles', 'blocks', 'step'])
def test_crossing_runs_end_to_end_on_the_sim(kind):
    dog, run = make(kind)
    cc.custom_terrain(run)
    total = run.plan[0].distance
    assert dog.x == pytest.approx(total, abs=0.1)
    assert abs(dog.y) < 0.05
    assert any(e[0] == 'gait' for e in dog.events)
    assert dog.cmd == (0.0, 0.0, 0.0)


def test_gait_is_only_switched_standing_still():
    dog, run = make('troughs')
    cc.custom_terrain(run)
    last = (0.0, 0.0, 0.0)
    for e in dog.events:
        if e[0] == 'cmd':
            last = e[1:]
        else:
            assert last == (0.0, 0.0, 0.0)


def test_stall_is_retryable():
    dog, run = make('triangles', stall_x=0.3)
    with pytest.raises(ar.Retryable):
        run.walk(2.0, 0.12)


def test_tilt_aborts():
    dog, run = make('triangles', tilt=(0.8, 0.0))
    with pytest.raises(ar.Aborted):
        run.walk(1.0, 0.12)


def test_cancel_aborts():
    dog, run = make('triangles', cancel_at=1.0)
    with pytest.raises(ar.Aborted):
        run.walk(2.0, 0.12)


def test_heading_drift_is_corrected():
    dog, run = make('triangles', drift=0.05)
    run.walk(1.0, 0.12)
    assert abs(dog.y) < 0.1
