"""The TERRAIN hook (docs/TERRAIN_FUNCTION.md): the defaults keep the usual square-up and plan,
the arc keeps to the turn rules, and exit_side reads a corner off the map."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from lite3_obstacle_crossing.crossing_manager import Aborted, Retryable
from lite3_obstacle_crossing.terrain import (TERRAIN, TERRAIN_START, TerrainCell, TerrainRun,
                                             max_turn_deg)


class FakeManager:
    """Just enough of CrossingManager: a dog that moves on odometry as commanded."""

    def __init__(self, stuck=False):
        self.calls = []
        self.p = {'global_frame': 'map', 'odom_frame': 'odom', 'cross_timeout_factor': 3.0,
                  'cross_timeout_extra': 10.0, 'cmd_rate': 1000.0, 'max_tilt_deg': 35.0,
                  'cross_standoff': 0.45}
        self.current_gait = 'rug_general'
        self.pose = [0.0, 0.0, 0.0]
        self.stuck = stuck
        self.tilt = (0.0, 0.0)
        self.map = None
        self.last_along = 0.0

    def get_logger(self):
        return SimpleNamespace(info=print, warn=print, error=print)

    def run_plan(self, o, plan, gh):
        self.calls.append(('run_plan', o, plan))

    def robot(self, frame):
        return tuple(self.pose)

    def check_cancel(self, gh):
        pass

    def send_vel(self, vx=0.0, vy=0.0, wz=0.0):
        if self.stuck:
            return
        dt = 0.05                               # each command moves the dog 50 ms worth
        self.pose[2] += wz * dt
        self.pose[0] += vx * dt * math.cos(self.pose[2])
        self.pose[1] += vx * dt * math.sin(self.pose[2])

    def set_state(self, name, gh, progress=0.0):
        pass

    def staging_pose(self, o, standoff):
        x, y, yaw = o.entry
        return x - standoff * math.cos(yaw), y - standoff * math.sin(yaw), yaw


def cell(kind='terrain_cell'):
    return SimpleNamespace(type=kind, id=3, depth=1.1, entry_step_height=0.1, face_width=1.1,
                           entry=(1.0, 0.0, 0.0))


def test_defaults_keep_square_up_and_the_plan():
    cm = FakeManager()
    o = cell()
    assert TERRAIN_START(TerrainCell(cm, o)) is None
    TERRAIN(TerrainRun(cm, None, o, ['seg']))
    assert cm.calls == [('run_plan', o, ['seg'])]


def test_turn_rules():
    # caven 2026-11-13: blocks and triangles are terrain cells like the rest, 30 deg at most
    for kind in ('terrain_blocks', 'terrain_triangles', 'terrain_cell'):
        assert max_turn_deg(kind) == 30
    TerrainRun(FakeManager(), None, cell('terrain_blocks'), []).arc(1.0, 0.2, 10)
    with pytest.raises(ValueError):
        TerrainRun(FakeManager(), None, cell(), []).arc(1.0, 0.2, 35)


def test_arc_turns_as_asked():
    cm = FakeManager()
    TerrainRun(cm, None, cell(), []).arc(1.0, 0.2, 30)
    assert math.degrees(cm.pose[2]) == pytest.approx(30, abs=2)
    assert cm.last_along >= 1.0


def test_arc_stall_is_a_retry_and_tilt_an_abort():
    run = TerrainRun(FakeManager(stuck=True), None, cell(), [])
    with pytest.raises(Retryable):
        run.arc(1.0, 0.2, 0, stall_time=0.05)
    cm = FakeManager()
    cm.tilt = (0.0, math.radians(40))
    with pytest.raises(Aborted):
        TerrainRun(cm, None, cell(), []).arc(1.0, 0.2, 0)


def grid_msg(data, res=0.05, ox=-1.0, oy=-2.0):
    h, w = data.shape
    return SimpleNamespace(info=SimpleNamespace(height=h, width=w, resolution=res,
                                                origin=SimpleNamespace(
                                                    position=SimpleNamespace(x=ox, y=oy))),
                           data=data.ravel().tolist())


def test_exit_side_reads_a_corner():
    # a cell from x 1.0 to 2.1, y -0.55 to 0.55: far wall at x 2.1, right wall at y -0.55,
    # open to the left (+y)
    res, ox, oy = 0.05, -1.0, -2.0
    d = np.zeros((80, 100), dtype=np.int16)

    def wall(x0, x1, y0, y1):
        d[int((y0 - oy) / res):int((y1 - oy) / res) + 1,
          int((x0 - ox) / res):int((x1 - ox) / res) + 1] = 100
    wall(2.1, 2.15, -0.6, 2.0)         # far wall
    wall(1.0, 2.15, -0.6, -0.55)       # right wall
    cm = FakeManager()
    cm.map = grid_msg(d, res, ox, oy)
    assert TerrainCell(cm, cell()).exit_side() == 'left'
    d[:, :] = 0
    wall(1.0, 2.15, -0.6, -0.55)
    wall(1.0, 2.15, 0.55, 0.6)
    cm.map = grid_msg(d, res, ox, oy)
    assert TerrainCell(cm, cell()).exit_side() == 'straight'


def test_example_corner_start_and_arc():
    from lite3_obstacle_crossing.terrain import inner_arc_terrain, inner_corner_start
    cm = FakeManager()
    c = TerrainCell(cm, cell())
    c.exit_side = lambda: 'left'
    x, y, yaw = inner_corner_start(c)
    assert x == pytest.approx(0.55) and y == pytest.approx(0.2)
    assert math.degrees(yaw) == pytest.approx(15)
    b = TerrainCell(cm, cell('terrain_blocks'))
    b.exit_side = lambda: 'left'
    assert inner_corner_start(b) is not None          # blocks may turn too (30 deg)
    b.exit_side = lambda: 'straight'
    assert inner_corner_start(b) is None              # square on a straight cell
    seg = SimpleNamespace(gait='rug_general', distance=1.0, speed=0.2)
    cm.switch_gait = lambda name, gh: None
    inner_arc_terrain(TerrainRun(cm, None, cell(), [seg], start=(0, 0, 0), exit_side='right'))
    assert math.degrees(cm.pose[2]) == pytest.approx(-30, abs=2)
