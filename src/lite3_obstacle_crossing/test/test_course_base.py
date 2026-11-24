"""The course stands on a base ~10 cm above the lab floor, with 55 cm walls (caven, 2026-11-03).

The floor must be the one the dog stands on: from the base the lab floor past the edge is the
lowest floor in view, and taking it would make the whole base a 10 cm obstacle."""

import os

import numpy as np
import pytest

from lite3_obstacle_crossing.geometry import (DetectorParams, detect_obstacles,
                                              estimate_floor_near, estimate_floor_z)
from lite3_obstacle_crossing.obstacle_types import load_config

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'obstacles.yaml')
RNG = np.random.default_rng(5)
BASE = 0.10
NEAR = 0.57          # the Gemini (20 deg down) sees the floor from about here (m ahead of base_link)


def plane(x0, x1, y0, y1, z, step=0.03):
    X, Y = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    return np.stack([X.ravel(), Y.ravel(), np.full(X.size, z)], 1)


def face(x, y0, y1, z0, z1, step=0.015):
    Y, Z = np.meshgrid(np.arange(y0, y1, step), np.arange(z0, z1, step))
    return np.stack([np.full(Y.size, x), Y.ravel(), Z.ravel()], 1)


def noisy(*parts):
    p = np.vstack(parts)
    return p + RNG.normal(0, 0.003, p.shape)


def floors(pts, p=DetectorParams()):
    return (estimate_floor_z(pts[:, 2], p),
            estimate_floor_near(pts[:, 0], pts[:, 1], pts[:, 2], p))


def test_on_the_base_near_its_edge_the_floor_is_the_base():
    # dog at the origin on the base, its edge 0.9 m ahead, lab floor beyond (a lot of it in view)
    pts = noisy(plane(NEAR, 0.9, -1.0, 1.0, BASE), face(0.9, -1.0, 1.0, 0.0, BASE),
                plane(0.9, 3.5, -1.5, 1.5, 0.0))
    glob, near = floors(pts)
    assert abs(glob) < 0.02                      # the old rule: lowest floor in view
    assert abs(near - BASE) < 0.02
    p = DetectorParams(fixed_floor_z=near)
    _, cands = detect_obstacles(pts, np.array([0.25, 0.0]), p)
    assert not cands                             # the base it stands on is not an obstacle


def test_start_on_the_lab_floor_sees_a_10cm_step_onto_the_base():
    # lab floor up to 1.2 m, then the base with two 55 cm cell walls on it
    pts = noisy(plane(NEAR, 1.2, -1.5, 1.5, 0.0), face(1.2, -1.5, 1.5, 0.0, BASE),
                plane(1.2, 3.5, -1.5, 1.5, BASE),
                face(2.3, -1.5, -0.55, BASE, 0.55), face(2.3, 0.55, 1.5, BASE, 0.55))
    glob, near = floors(pts)
    assert abs(near) < 0.02
    p = DetectorParams(fixed_floor_z=near)
    _, cands = detect_obstacles(pts, np.array([0.25, 0.0]), p)
    steps = [c.entry_step_height for c in cands]
    assert any(abs(s - BASE) < 0.03 for s in steps), steps
    assert all(s <= p.max_entry_step for s in steps)


def test_squared_up_at_stairs_the_floor_is_still_the_floor():
    # nose 0.45 m from the first riser: only a short strip of floor before the 15 cm tread
    x = 0.75
    pts = noisy(plane(NEAR, x, -1.0, 1.0, 0.0), face(x, -0.45, 0.45, 0.0, 0.15),
                plane(x, x + 0.25, -0.45, 0.45, 0.15), face(x + 0.25, -0.45, 0.45, 0.15, 0.25),
                plane(x + 0.25, x + 0.6, -0.45, 0.45, 0.25),
                plane(x, 3.0, 0.45, 1.0, 0.0), plane(x, 3.0, -1.0, -0.45, 0.0))
    _, near = floors(pts)
    assert abs(near) < 0.02


def test_cell_walls_above_the_base_are_still_tall():
    # 45 cm above the base the walls must still be walls (tall_height 0.40 above the floor)
    p = DetectorParams()
    assert 0.45 > p.tall_height
    cfg = load_config(CONFIG)
    lo, hi = cfg.type_by_name('terrain_triangles').max_height
    assert lo <= 0.45 <= hi and lo <= 0.55 <= hi


# --- block field and trough cell (caven, 2026-11-03) ---------------------------------------

from test_arena_geometry import floor as arena_floor  # noqa: E402
from test_geometry import surface_points  # noqa: E402

CELL = 1.1      # inside floor, wall to wall
HALF_W = 0.55   # half the inside width (not measured yet; about square)


def block_heights(seed, rows=8, cols=8):
    """~14 cm on average, neighbours 2.5-10 cm apart (a random walk kept in 9-19 cm)."""
    rng = np.random.default_rng(seed)
    h = np.zeros((rows, cols))
    for i in range(rows):
        for j in range(cols):
            if i == 0 and j == 0:
                h[i, j] = 0.14
                continue
            ref = h[i, j - 1] if j else h[i - 1, j]
            d = rng.uniform(0.025, 0.10) * rng.choice([-1, 1])
            if not 0.09 <= ref + d <= 0.19:
                d = -d
            h[i, j] = np.clip(ref + d, 0.09, 0.19)
    return h


def walled_cell(inside):
    """inside(u, v, mask) -> heights inside the cell; 45 cm walls on both sides."""
    def f(u, v):
        out = np.full(u.shape, np.nan)
        m = (u >= 0) & (u <= CELL) & (np.abs(v) <= HALF_W)
        out[m] = inside(u, v)[m]
        out[(u >= -0.3) & (u <= CELL + 0.3) & (np.abs(v) > HALF_W) & (np.abs(v) <= HALF_W + 0.04)] = 0.45
        return out
    return f


def blocks(seed, empty=0.3):
    """The lab's block cell has empty slots: the floor shows between the blocks (holes 0.29-0.38
    in the 2026-11-05 sample layout bags)."""
    h = block_heights(seed)
    gaps = np.random.default_rng(100 + seed).random(h.shape) < empty
    gaps[0] = False                                  # the front row is whole (as in the bags)
    h[gaps] = 0.0
    pitch = CELL / h.shape[0]

    def inside(u, v):
        i = np.clip((u / pitch).astype(int), 0, h.shape[0] - 1)
        j = np.clip(((v + HALF_W) / (2 * HALF_W / h.shape[1])).astype(int), 0, h.shape[1] - 1)
        return h[i, j]
    return walled_cell(inside)


def troughs():
    def inside(u, v):
        out = np.full(u.shape, 0.10)                 # rim and slats
        for k in range(4):
            u0 = 0.06 + k * 0.23                     # 17 cm troughs, 6 cm slats
            out[(u >= u0) & (u < u0 + 0.17) & (np.abs(v) < HALF_W - 0.05)] = 0.0   # 10 cm deep
        return out
    return walled_cell(inside)


def cell_scene(f, origin=(1.0, 0.0)):
    return np.vstack([arena_floor(-1.0, 3.0, -1.0, 1.0, 0.03, f, origin),
                      surface_points(f, np.arange(-0.4, CELL + 0.4, 0.015),
                                     np.arange(-0.8, 0.8, 0.015), 0.0, origin)])


@pytest.mark.parametrize('seed', range(6))
def test_blocks_cell_is_terrain_blocks_in_h_step(seed):
    p = DetectorParams(max_rough_entry_step=0.22)   # the tall front blocks need the higher cap
    _, cands = detect_obstacles(cell_scene(blocks(seed)), np.array([0.0, 0.0]), p)
    assert len(cands) == 1
    c = cands[0]
    cfg = load_config(CONFIG)
    assert cfg.classify(c) == 'terrain_blocks', (c.entry_step_height, c.edge_roughness, c.inner_height)
    # H-Step on the blocks, but a front row over 15 cm is a step up: rugged General (caven
    # 2026-11-22, "standardize for now")
    # (and every terrain tile counts as on a 20 cm box while LITE3_BOX_TILES is on)
    from lite3_obstacle_crossing.obstacle_types import BOX_TILES
    want = 'rug_general' if BOX_TILES or c.entry_step_height > 0.15 else 'rug_h_step'
    assert [s.gait for s in cfg.plan('terrain_blocks', c.depth, c.entry_step_height)] == [want]


def test_trough_cell_is_a_terrain_cell():
    _, cands = detect_obstacles(cell_scene(troughs()), np.array([0.0, 0.0]), DetectorParams())
    assert len(cands) == 1
    c = cands[0]
    assert load_config(CONFIG).classify(c) == 'terrain_cell', (c.entry_step_height, c.inner_height)
    assert c.edge_roughness < 0.025


def test_stairs_edge_is_smooth(monkeypatch):
    from lite3_obstacle_crossing import obstacle_types
    monkeypatch.setattr(obstacle_types, 'BOX_TILES', False)   # no handrails in this model
    from test_geometry import stairs
    pts = np.vstack([arena_floor(-1.0, 3.0, -1.0, 1.0, 0.03, stairs, (1.2, 0.0)),
                     surface_points(stairs, np.arange(-0.02, 0.52, 0.015),
                                    np.arange(-0.45, 0.45, 0.015), 0.0, (1.2, 0.0))])
    _, cands = detect_obstacles(pts, np.array([0.2, 0.0]), DetectorParams())
    assert len(cands) == 1
    assert cands[0].edge_roughness < 0.025
    assert load_config(CONFIG).classify(cands[0]) == 'stairs'


@pytest.mark.parametrize('yaw_deg', [0, 20, -30, 90, 180])
def test_ramp_and_ledge_box_is_not_terrain_blocks(yaw_deg):
    """Its face changes height once (ramp half, ledge half): an uneven entry, but not blocks."""
    import math
    from test_geometry import box, floor
    yaw, origin = math.radians(yaw_deg), (1.2, 0.3)
    pts = np.vstack([floor(-3, 4, -3, 3), surface_points(box, np.arange(-0.02, 1.62, 0.015),
                                                         np.arange(-0.82, 0.82, 0.015), yaw, origin)])
    sensor = np.array(origin) - 1.5 * np.array([math.cos(yaw), math.sin(yaw)])
    _, cands = detect_obstacles(pts, sensor, DetectorParams(max_rough_entry_step=0.22))
    assert len(cands) == 1
    assert cands[0].edge_steps < 4
    assert load_config(CONFIG).classify(cands[0]) != 'terrain_blocks'
