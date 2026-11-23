"""custom_code: the crossings built from the real-dog findings (no ROS needed)."""
import math
import sys
import types
from types import SimpleNamespace

import pytest

try:
    from lite3_obstacle_crossing.crossing_manager import Aborted, Retryable
except ImportError:                       # no ROS here: stand in the two exceptions
    mod = types.ModuleType('lite3_obstacle_crossing.crossing_manager')

    class Aborted(Exception):
        pass

    class Retryable(Aborted):
        def __init__(self, msg, backout=0.0):
            super().__init__(msg)
            self.backout = backout

    mod.Aborted, mod.Retryable = Aborted, Retryable
    sys.modules['lite3_obstacle_crossing.crossing_manager'] = mod

from lite3_obstacle_crossing.custom_code import (Tuning, chunk_plan, custom_start,  # noqa: E402
                                                 custom_terrain, step_up_crossing, turn_in_place)
from lite3_obstacle_crossing.terrain import TerrainCell, TerrainRun  # noqa: E402


class FakeManager:
    def __init__(self, fail_at=None, fail_back=False):
        self.log = []                      # what happened, in order
        self.p = {'global_frame': 'map', 'odom_frame': 'odom', 'cross_timeout_factor': 3.0,
                  'cross_timeout_extra': 10.0, 'cmd_rate': 1000.0, 'max_tilt_deg': 35.0,
                  'cross_standoff': 0.45, 'approach_speed': 0.10}
        self.current_gait = 'flat_slow'
        self.pose = [0.0, 0.0, 0.0]
        self.tilt = (0.0, 0.0)
        self.last_along = 0.0
        self.fail_at = fail_at             # (drive number, metres got before the stall)
        self.fail_back = fail_back         # stall while reversing
        self.drives = 0

    def get_logger(self):
        return SimpleNamespace(info=print, warn=print, error=print)

    def switch_gait(self, name, gh):
        self.log.append(('gait', name))
        self.current_gait = name

    def drive_straight(self, distance, speed, gh, state, timeout, check_tilt, reverse=False):
        if reverse:
            if self.fail_back:
                raise Retryable('stalled backing', 0.0)
            self.pose[0] -= distance
            self.last_along = distance
            self.log.append(('back', round(distance, 3), speed))
            return
        self.drives += 1
        if self.fail_at and self.fail_at[0] == self.drives:
            self.pose[0] += self.fail_at[1]
            self.last_along = self.fail_at[1]
            raise Retryable('stalled', self.last_along)
        self.pose[0] += distance
        self.last_along = distance
        self.log.append(('walk', round(distance, 3), speed))

    def hold(self, seconds, gh):
        self.log.append(('pause', seconds))

    def robot(self, frame):
        return tuple(self.pose)

    def check_cancel(self, gh):
        pass

    def send_vel(self, vx=0.0, vy=0.0, wz=0.0):
        self.pose[2] += wz * 0.05

    def set_state(self, name, gh, progress=0.0):
        pass


def run_for(kind, total=2.2, speed=0.12, step=0.10, cm=None, exit_side=None):
    cm = cm or FakeManager()
    o = SimpleNamespace(type=kind, id=1, depth=1.1, entry_step_height=step, face_width=1.1)
    plan = [SimpleNamespace(gait='rug_general', distance=total, speed=speed)]
    return cm, TerrainRun(cm, None, o, plan, exit_side=exit_side)


def test_chunk_plan_covers_the_distance_and_stops_at_the_edge():
    c = chunk_plan(2.2, 0.45, 0.20)
    assert sum(c) == pytest.approx(2.2)
    assert c[0] == pytest.approx(0.45)               # the move up to the edge, then a pause
    assert all(d >= 0.05 for d in c)                 # no sliver at the end
    assert chunk_plan(0.3, 0.45, 0.20) == [pytest.approx(0.3)]
    assert chunk_plan(0.0, 0.45, 0.20) == []


def settles(cm):
    """The pauses that matter: 3 s or more (the settle checks add 0.5 s holds)."""
    return [e for e in cm.log if e[0] == 'pause' and e[1] >= 3.0]


def test_troughs_use_h_step_and_pause_after_every_move():
    cm, run = run_for('terrain_cell')
    custom_terrain(run)
    assert cm.log[0] == ('gait', 'rug_h_step')
    walks = [e for e in cm.log if e[0] == 'walk']
    assert sum(w[1] for w in walks) == pytest.approx(2.2)
    assert all(w[2] == 0.08 for w in walks[:-1])
    assert walks[-1][2] == 0.05                      # stepping out is slower
    assert len(settles(cm)) == len(walks) and all(p[1] <= 5.0 for p in settles(cm))
    # after every move: the pause, then the settle check, before the next move
    order = [e[0] for e in cm.log[1:]]
    for i, k in enumerate(order):
        if k == 'walk' and i > 0:
            assert order[i - 1] == 'pause'


def test_troughs_stall_on_the_cell_backs_out_slowly_in_small_moves():
    cm = FakeManager(fail_at=(4, 0.05))
    _, run = run_for('terrain_cell', cm=cm)
    start_x = cm.pose[0]
    with pytest.raises(Retryable) as e:
        custom_terrain(run)
    assert e.value.backout == 0.0                    # nothing left for the manager to reverse
    backs = [x for x in cm.log if x[0] == 'back']
    assert backs and all(b[1] <= 0.15 + 1e-9 and b[2] == 0.05 for b in backs)
    assert cm.pose[0] == pytest.approx(start_x, abs=0.01)    # back at the start pose
    # each reverse move is followed by a full pause
    idx = [i for i, x in enumerate(cm.log) if x[0] == 'back']
    for i in idx:
        assert cm.log[i + 1] == ('pause', 4.0)


def test_troughs_stall_while_backing_out_needs_a_person():
    cm = FakeManager(fail_at=(4, 0.05), fail_back=True)
    _, run = run_for('terrain_cell', cm=cm)
    with pytest.raises(Aborted) as e:
        custom_terrain(run)
    assert not isinstance(e.value, Retryable)
    assert 'needs a person' in str(e.value)


def test_troughs_stall_before_moving_is_still_a_retry():
    cm = FakeManager(fail_at=(1, 0.0))
    _, run = run_for('terrain_cell', cm=cm)
    with pytest.raises(Retryable):
        custom_terrain(run)
    assert not [x for x in cm.log if x[0] == 'back']


def test_dog_that_will_not_settle_is_an_abort():
    cm, run = run_for('terrain_cell')
    cm.tilt = (0.0, math.radians(10))                # over the 6 deg settle limit
    with pytest.raises(Aborted) as e:
        custom_terrain(run, Tuning(settle_timeout=0.05))
    assert 'did not settle' in str(e.value)


def test_stall_near_the_end_counts_as_crossed():
    cm = FakeManager(fail_at=(9, 0.05))
    _, run = run_for('terrain_cell', cm=cm)
    custom_terrain(run)                              # no exception: within 0.35 m of the end


def test_slopes_use_general_in_one_straight_move_when_h_step_everywhere_is_off():
    cm, run = run_for('terrain_triangles', speed=0.12)
    custom_terrain(run, Tuning(all_h_step=False))
    assert cm.log[0] == ('gait', 'rug_general')
    assert [e for e in cm.log if e[0] == 'walk'] == [('walk', 2.2, 0.12)]


def test_every_cell_is_h_step_by_default_and_the_gait_is_set_once():
    for kind in ('terrain_cell', 'terrain_triangles', 'terrain_blocks'):
        cm, run = run_for(kind, speed=0.12)
        custom_terrain(run)
        gaits = [e for e in cm.log if e[0] == 'gait']
        assert gaits == [('gait', 'rug_h_step')], kind
        assert all(e[2] <= 0.08 + 1e-9 for e in cm.log if e[0] == 'walk'), kind


def test_slope_is_one_forward_move_in_h_step():
    cm, run = run_for('terrain_triangles', speed=0.12)
    custom_terrain(run)
    assert [e for e in cm.log if e[0] == 'walk'] == [('walk', 2.2, 0.08)]


def test_slopes_with_a_tall_first_step_switch_to_h_step():
    cm, run = run_for('terrain_triangles', step=0.18)
    custom_terrain(run)
    assert cm.log[0] == ('gait', 'rug_h_step')


def test_slope_exit_turn_is_separate_from_walking_and_within_30_deg():
    cm, run = run_for('terrain_triangles', exit_side='left')
    custom_terrain(run, Tuning(exit_turn_deg=45.0, turn_tol_deg=3.0))
    assert math.degrees(cm.pose[2]) == pytest.approx(30, abs=4)      # capped at 30
    assert cm.pose[0] == pytest.approx(2.2)       # only the walk moved it: the turn was on the spot


def test_turn_in_place_refuses_more_than_30_deg():
    _, run = run_for('terrain_cell')
    with pytest.raises(ValueError):
        turn_in_place(run, 35)


def test_unknown_kinds_keep_the_default():
    calls = []
    cm, run = run_for('stairs')
    cm.run_plan = lambda o, plan, gh: calls.append(plan)
    custom_terrain(run)
    assert len(calls) == 1 and cm.log == []


def test_blocks_are_h_step_in_one_committed_move():
    cm, run = run_for('terrain_blocks')
    custom_terrain(run)
    assert cm.log[0] == ('gait', 'rug_h_step')
    assert [e for e in cm.log if e[0] == 'walk'] == [('walk', 2.2, 0.08)]


def test_committed_troughs_move_to_the_edge_then_once():
    cm, run = run_for('terrain_cell')
    custom_terrain(run, Tuning(committed=True))
    walks = [e for e in cm.log if e[0] == 'walk']
    assert [w[1] for w in walks] == [pytest.approx(0.45), pytest.approx(1.75)]
    assert len(settles(cm)) == 2                     # pause at the edge and after, none between


def test_start_is_the_usual_square_up():
    cm, run = run_for('terrain_cell')
    assert custom_start(TerrainCell(cm, run.obstacle)) is None


def test_step_up_switches_gait_only_while_standing_still():
    cm, run = run_for('course_step', total=1.0)
    step_up_crossing(run)
    kinds = [e for e in cm.log if e[0] in ('gait', 'walk', 'pause')]
    # flat walk of 0.20 m (0.45 - 0.25), stand, switch to H-Step, climb the rest, pause
    assert kinds[0] == ('gait', 'flat_slow') or kinds[0][0] == 'walk'
    walks = [e for e in kinds if e[0] == 'walk']
    assert walks[0][1] == pytest.approx(0.20) and walks[1][1] == pytest.approx(0.80)
    i = kinds.index(('gait', 'rug_h_step'))
    assert kinds[i - 1][0] == 'pause'                # stood still before the switch
    assert kinds[-1][0] == 'pause'                   # and again after the climb


def test_turn_is_not_held_to_an_exact_angle():
    cm, run = run_for('terrain_triangles', exit_side='left')
    custom_terrain(run, Tuning(exit_turn_deg=30.0))                  # default 10 deg tolerance
    assert 15 <= math.degrees(cm.pose[2]) <= 31
    assert cm.pose[0] == pytest.approx(2.2)
