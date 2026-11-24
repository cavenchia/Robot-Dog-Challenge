"""The roller cell crossing and the step-height gait rule (no ROS needed)."""
import pytest

from test_custom_code import FakeManager, run_for, settles   # same fake dog as custom_code
from lite3_obstacle_crossing import terrain
from lite3_obstacle_crossing.terrain import gait_for_step, largest_step, roller_terrain


def test_gait_for_step_thresholds():
    assert gait_for_step(0.10) == 'rug_general'
    assert gait_for_step(0.12) == 'rug_general'
    assert gait_for_step(0.121) == 'rug_h_step'
    assert gait_for_step(0.15) == 'rug_h_step'
    assert gait_for_step(0.16) is None


def test_largest_step_is_the_biggest_rise_not_the_height():
    assert largest_step([0.10, 0.10, 0.10]) == pytest.approx(0.10)
    # the 10 cm cell with a 15 cm roller on it: biggest rise is the roller
    assert largest_step([0.10, 0.10, 0.25, 0.25, 0.10]) == pytest.approx(0.15)
    assert largest_step([0.0, 0.0]) == 0.0
    assert largest_step([0.20, 0.05]) == pytest.approx(0.20)     # falls are not steps
    # a gap in the data cannot invent a step, only hide one
    assert largest_step([0.10, None, 0.10]) == pytest.approx(0.10)


def test_roller_switches_gait_once_before_any_move_and_pauses_after_each():
    cm, run = run_for('terrain_triangles')
    roller_terrain(run)
    gaits = [e for e in cm.log if e[0] == 'gait']
    assert gaits == [('gait', 'rug_h_step')]
    assert cm.log[0] == ('gait', 'rug_h_step')           # before the first move, standing
    walks = [e for e in cm.log if e[0] == 'walk']
    assert sum(w[1] for w in walks) == pytest.approx(2.2)
    assert walks[-1][2] == 0.05                          # stepping out is slower
    assert len(settles(cm)) == len(walks)


def test_roller_backs_out_slowly_and_tries_again_without_a_limit_on_tries():
    cm, run = run_for('terrain_triangles', cm=FakeManager(fail_at=(3, 0.1)))
    roller_terrain(run)
    backs = [e for e in cm.log if e[0] == 'back']
    assert backs and all(b[2] == 0.05 for b in backs)    # slow, in small steps
    assert all(b[1] <= 0.15 + 1e-9 for b in backs)
    assert [e for e in cm.log if e[0] == 'gait'] == [('gait', 'rug_h_step')]
    walks = [e for e in cm.log if e[0] == 'walk']
    assert walks and cm.pose[0] == pytest.approx(2.2, abs=1e-6)   # got all the way over


def test_terrain_uses_it_only_when_switched_on(monkeypatch):
    cm, run = run_for('terrain_triangles')
    cm.run_plan = lambda o, plan, gh: cm.log.append(('default plan',))
    monkeypatch.setattr(terrain, 'ROLLER_CELL', False)
    terrain.TERRAIN(run)                                 # default: the manager's own plan
    assert cm.log == [('default plan',)]
    cm2, run2 = run_for('terrain_triangles')
    monkeypatch.setattr(terrain, 'ROLLER_CELL', True)
    terrain.TERRAIN(run2)
    assert cm2.log[0] == ('gait', 'rug_h_step')
