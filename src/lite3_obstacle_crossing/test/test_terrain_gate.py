import math

import numpy as np
import pytest

gate = pytest.importorskip('lite3_obstacle_crossing.terrain_gate')


class _P:
    def __init__(self, x, y, yaw):
        self.position = type('p', (), {'x': x, 'y': y, 'z': 0.0})()
        self.orientation = type('q', (), {'x': 0.0, 'y': 0.0, 'z': math.sin(yaw / 2),
                                          'w': math.cos(yaw / 2)})()


class _O:
    def __init__(self, t, x, y, yaw, depth=1.1, width=0.9, confirmed=True):
        self.type, self.confirmed = t, confirmed
        self.entry_pose = _P(x, y, yaw)
        self.depth, self.face_width = depth, width


def test_regions_only_confirmed_passable():
    obs = [_O('terrain_cell', 1, 0, 0), _O('stairs', 3, 0, 0), _O('terrain_blocks', 5, 0, 0, confirmed=False)]
    r = gate.regions_from(obs, set(gate.PASSABLE))
    assert len(r) == 1 and r[0][:2] == (1, 0)


def test_mask_drops_low_points_inside_only():
    r = gate.regions_from([_O('terrain_cell', 1.0, 0.0, 0.0)], set(gate.PASSABLE))
    pts = np.array([[1.5, 0.0, 0.15],    # a slat in the cell: dropped
                    [1.5, 0.0, 0.60],    # above the cell: kept
                    [1.5, 0.49, 0.45],   # the side wall's top: kept
                    [0.5, 0.0, 0.15],    # before the cell: kept
                    [2.2, 0.0, 0.2]])    # just past the far edge (pad): dropped
    keep = gate.gate_mask(pts, r, 0.0, 0.38)
    assert keep.tolist() == [False, True, True, True, False]


def test_mask_rotated_track():
    r = gate.regions_from([_O('terrain_triangles', 0.0, 0.0, math.pi / 2)], set(gate.PASSABLE))
    keep = gate.gate_mask(np.array([[0.0, 0.5, 0.2], [0.5, 0.0, 0.2]]), r, 0.0, 0.38)
    assert keep.tolist() == [False, True]


def test_robot_near():
    r = gate.regions_from([_O('terrain_cell', 1.0, 0.0, 0.0)], set(gate.PASSABLE))
    assert gate.robot_near((0.8, 0.0, 0.0), r)        # nose 0.35 m ahead is on it
    assert not gate.robot_near((0.2, 0.0, math.pi), r)


def test_grid_regions_whole_cell():
    # start at (0.5, 0.5) facing +y in 1 m cells; a track seen 0.75 m into the cell above
    o = _O('terrain_cell', 0.5, 1.75, math.pi / 2, depth=0.06, width=0.5)
    r = gate.grid_regions([o], set(gate.PASSABLE), (0.5, 0.5, math.pi / 2), 1.0)
    keep = gate.gate_mask(np.array([[0.5, 1.1, 0.2], [0.5, 1.9, 0.2], [0.5, 0.5, 0.2]]), r, 0.0, 0.38)
    assert keep.tolist() == [False, False, True]
