"""Unit tests for the point-cloud geometry and tracking (no ROS needed)."""

import math
import os

import numpy as np
import pytest

from lite3_obstacle_crossing.geometry import (DetectorParams, detect_obstacles, find_entry,
                                              min_area_rect)
from lite3_obstacle_crossing.obstacle_types import STEPUP_SPEED, Tracker, load_config


@pytest.fixture(autouse=True)
def _no_box_tiles(monkeypatch):
    # these stairs models have no handrails: the LITE3_BOX_TILES "no rails, step over 14 cm"
    # rule is tested in test_rail_stairs.py
    from lite3_obstacle_crossing import obstacle_types
    monkeypatch.setattr(obstacle_types, 'BOX_TILES', False)


CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'obstacles.yaml')


def surface_points(heightfn, xs, ys, yaw=0.0, origin=(0.0, 0.0), seed=0):
    """Sample a heightfield defined in a local frame, rotated by yaw and moved to origin.
    Only the top surfaces and vertical faces visible from -x are sampled (enough for tests)."""
    rng = np.random.default_rng(seed)
    U, V = np.meshgrid(xs, ys, indexing='ij')
    H = heightfn(U, V)
    pts = []
    m = ~np.isnan(H)
    pts.append(np.stack([U[m], V[m], H[m]], 1))
    # vertical faces between neighbouring u samples
    for i in range(len(xs) - 1):
        h0 = np.nan_to_num(H[i], nan=0.0)
        h1 = np.nan_to_num(H[i + 1], nan=0.0)
        for j in np.nonzero(h1 > h0 + 0.02)[0]:
            for z in np.arange(h0[j], h1[j], 0.02):
                pts.append(np.array([[xs[i + 1], ys[j], z]]))
    P = np.vstack(pts)
    c, s = math.cos(yaw), math.sin(yaw)
    X = origin[0] + c * P[:, 0] - s * P[:, 1]
    Y = origin[1] + s * P[:, 0] + c * P[:, 1]
    out = np.stack([X, Y, P[:, 2]], 1)
    return out + rng.normal(0, 0.003, out.shape)


def floor(x0=-1.5, x1=3.0, y0=-2.0, y1=2.0, step=0.03):
    xs, ys = np.arange(x0, x1, step), np.arange(y0, y1, step)
    X, Y = np.meshgrid(xs, ys)
    return np.stack([X.ravel(), Y.ravel(), np.zeros(X.size)], 1)


def stairs(u, v):
    out = np.full(u.shape, np.nan)
    inside = np.abs(v) <= 0.4
    out[inside & (u >= 0) & (u < 0.18)] = 0.15
    out[inside & (u >= 0.18) & (u < 0.32)] = 0.25
    out[inside & (u >= 0.32) & (u < 0.50)] = 0.15
    return out


def box(u, v):
    out = np.full(u.shape, np.nan)
    inside = (u >= 0) & (u <= 1.6) & (np.abs(v) <= 0.8)
    out[inside] = 0.10
    core = inside & (u >= 0.03) & (np.abs(v) <= 0.77)
    out[core & (v < 0)] = 0.20
    left = core & (v >= 0)
    ramp = 0.10 + math.tan(math.radians(15)) * np.minimum(u - 0.03, 1.57 - u)
    out[left] = ramp[left]
    out[inside & (np.abs(v) > 0.77)] = 0.60
    return out




@pytest.mark.parametrize('yaw_deg', [0, 15, -30, 90])
def test_stairs_entry_found(yaw_deg):
    yaw = math.radians(yaw_deg)
    origin = (1.2, 0.3)
    pts = np.vstack([floor(), surface_points(stairs, np.arange(-0.02, 0.52, 0.015),
                                             np.arange(-0.45, 0.45, 0.015), yaw, origin)])
    # sensor in front of the face
    sensor = np.array(origin) - 1.0 * np.array([math.cos(yaw), math.sin(yaw)])
    fz, cands = detect_obstacles(pts, sensor, DetectorParams())
    assert abs(fz) < 0.01
    assert len(cands) == 1
    c = cands[0]
    assert np.hypot(*(c.entry_xy - origin)) < 0.06
    assert abs(math.atan2(math.sin(c.yaw - yaw), math.cos(c.yaw - yaw))) < math.radians(4)
    assert 0.13 < c.entry_step_height < 0.17
    assert 0.4 < c.depth < 0.6
    assert 0.7 < c.face_width < 0.9
    cfg = load_config(CONFIG)
    assert cfg.classify(c) == 'stairs'


def test_box_picks_low_left_entry():
    yaw = math.radians(-90)
    origin = (1.0, 1.5)
    pts = np.vstack([floor(-1, 3, -1, 3.5), surface_points(
        box, np.arange(-0.02, 1.62, 0.015), np.arange(-0.82, 0.82, 0.015), yaw, origin)])
    sensor = np.array([1.0, 2.6])
    _, cands = detect_obstacles(pts, sensor, DetectorParams())
    assert len(cands) == 1
    c = cands[0]
    # left of the crossing direction (0,-1) is +x, so the entry must be at x > origin
    assert c.entry_xy[0] > origin[0] + 0.15
    assert abs(c.entry_xy[1] - origin[1]) < 0.06
    assert c.entry_step_height < 0.14
    assert load_config(CONFIG).classify(c) == 'terrain_triangles'


def test_twenty_cm_ledge_is_not_an_entry():
    def ledge(u, v):
        out = np.full(u.shape, np.nan)
        out[(u >= 0) & (u < 1.0) & (np.abs(v) < 0.6)] = 0.20
        return out
    pts = np.vstack([floor(), surface_points(ledge, np.arange(0, 1.0, 0.015),
                                             np.arange(-0.6, 0.6, 0.015))])
    _, cands = detect_obstacles(pts, np.array([-1.0, 0.0]), DetectorParams())
    assert cands == []


def test_narrow_gap_is_not_an_entry():
    centres = np.arange(0.02, 1.0, 0.04)
    heights = np.full(len(centres), 0.30)
    heights[10:16] = 0.10          # 24 cm wide low part: too narrow for the dog
    assert find_entry(centres, heights, DetectorParams()) is None
    heights[8:22] = 0.10           # 56 cm
    c, w, h = find_entry(centres, heights, DetectorParams())
    assert w >= 0.5 and h == pytest.approx(0.10)


def test_min_area_rect_rotated():
    rng = np.random.default_rng(0)
    pts = rng.uniform([-0.5, -0.2], [0.5, 0.2], (500, 2))
    a = math.radians(30)
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    r = min_area_rect(pts @ R.T + [2, 1])
    assert sorted(2 * r.half) == pytest.approx([0.4, 1.0], abs=0.03)
    assert np.allclose(r.center, [2, 1], atol=0.03)


def test_tracker_confirms_and_marks_far_side_crossed():
    yaw = 0.0
    origin = (1.2, 0.0)
    pts = np.vstack([floor(), surface_points(stairs, np.arange(-0.02, 0.52, 0.015),
                                             np.arange(-0.45, 0.45, 0.015), yaw, origin)])
    _, cands = detect_obstacles(pts, np.array([0.2, 0.0]), DetectorParams())
    tr = Tracker(confirm_count=3)
    for k in range(10):         # (the stairs confirm on 10 clouds)
        tr.update(cands, ['stairs'], float(k) * 0.3)
    assert len(tr.tracks) == 1 and tr.confirmed(tr.tracks[0])
    tr.mark_crossed(tr.tracks[0].id)
    # the far side seen from beyond the stairs is a new face pointing back: born crossed
    _, back = detect_obstacles(pts, np.array([2.6, 0.0]), DetectorParams())
    assert len(back) == 1 and back[0].direction[0] < 0
    tr.update(back, ['stairs'], 3.5)
    assert len(tr.tracks) == 2 and all(t.crossed for t in tr.tracks)


def test_tracker_curtain_beside_a_crossed_cell_stays_uncrossed():
    # 4x6b rounds 65-66: a curtain 0.4 m off a walked-over terrain cell was born "crossed"
    pts = np.vstack([floor(), surface_points(stairs, np.arange(-0.02, 0.52, 0.015),
                                             np.arange(-0.45, 0.45, 0.015), 0.0, (1.2, 0.0))])
    _, cands = detect_obstacles(pts, np.array([0.2, 0.0]), DetectorParams())
    tr = Tracker(confirm_count=3)
    tr.update(cands, ['terrain_cell'], 0.0)
    tr.mark_crossed(tr.tracks[0].id)
    # a new track born at the same spot, voted terrain_cell first, then curtain
    tr.tracks = []
    tr.update(cands, ['terrain_cell'], 1.0)
    assert tr.tracks[0].crossed
    for k in range(3):
        tr.update(cands, ['curtain'], 2.0 + k)
    assert tr.tracks[0].type == 'curtain' and not tr.tracks[0].crossed


def test_tracker_holds_a_curtain_seen_now_and_then():
    # seen once every 10-20 s (5x6 seed 230): the sightings add up instead of each one being
    # dropped after 5 s; a curtain confirms at 3, everything else still at 5 within 5 s
    pts = np.vstack([floor(), surface_points(stairs, np.arange(-0.02, 0.52, 0.015),
                                             np.arange(-0.45, 0.45, 0.015), 0.0, (1.2, 0.0))])
    _, cands = detect_obstacles(pts, np.array([0.2, 0.0]), DetectorParams())
    tr = Tracker()
    for k in range(3):
        tr.update(cands, ['curtain'], 15.0 * k)
    assert len(tr.tracks) == 1 and tr.confirmed(tr.tracks[0])
    tr = Tracker()
    for k in range(3):
        tr.update(cands, ['stairs'], 15.0 * k)
    assert len(tr.tracks) == 1 and not tr.confirmed(tr.tracks[0])


def test_config_plan_auto_distance():
    cfg = load_config(CONFIG)
    plan = cfg.plan('stairs', depth=0.3, entry_step_height=0.15, start_offset=0.45)
    assert plan[0].gait == 'rug_h_step'
    # depth seen (0.3) is below the measured min_depth (0.5), so 0.5 is used
    assert plan[0].distance == pytest.approx(0.45 + 0.5 + 0.61 / 2 + 0.35)
    unknown = cfg.plan('unknown', depth=0.3, entry_step_height=0.08)
    assert unknown[0].gait == 'rug_general'
    # a ~20 cm box tile is stepped up onto (real test mazes, 2026-11-22); taller is not
    up = cfg.plan('unknown', depth=0.3, entry_step_height=0.19)[0]
    assert up.gait == 'rug_general' and up.speed == pytest.approx(STEPUP_SPEED)
    assert cfg.plan('unknown', depth=0.3, entry_step_height=0.27) == []


def _quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def test_odom_tilt_error():
    from lite3_obstacle_crossing.geometry import odom_tilt_error, quat_to_matrix
    r, p = math.radians(-8.6), math.radians(8.2)
    # gravity's up seen from a body rolled/pitched like the dog on the triangles cell
    up_body = quat_to_matrix(*_quat(r, p, 0.0)).T @ np.array([0.0, 0.0, 1.0])
    # odom started there and calls that attitude level: odom -> base_link has no tilt
    assert odom_tilt_error(_quat(0, 0, 0.3), up_body) == pytest.approx(11.8, abs=0.3)
    # odom that agrees with gravity, at any yaw
    assert odom_tilt_error(_quat(r, p, 1.2), up_body * 9.8) == pytest.approx(0.0, abs=1e-6)
    assert math.isnan(odom_tilt_error(_quat(0, 0, 0), (0, 0, 0)))


def test_every_detector_param_is_declared_by_the_node():
    """A DetectorParams field the node doesn't declare crashes obstacle_detector at start-up
    (seen in Gazebo after adding hang_occluder_dist)."""
    import re
    from lite3_obstacle_crossing.geometry import DetectorParams
    src = open(os.path.join(os.path.dirname(__file__), '..', 'lite3_obstacle_crossing',
                            'obstacle_detector.py')).read()
    declared = set(re.findall(r"'(\w+)'", src))
    missing = [n for n in DetectorParams.__dataclass_fields__
               if n not in declared and n not in ('floor_bin', 'floor_min_fraction')]
    assert not missing


def test_step_up_gait_switch(monkeypatch):
    from lite3_obstacle_crossing.obstacle_types import step_up_gait
    assert step_up_gait('rug_general', 0.08) == 'rug_general'
    assert step_up_gait('rug_general', 0.12) == 'rug_h_step'
    assert step_up_gait('rug_h_step', 0.20) == 'rug_general'   # caven 2026-11-22
    monkeypatch.setenv('LITE3_STEPUP_GAIT', 'rug_h_step')
    assert step_up_gait('rug_general', 0.20) == 'rug_h_step'
    assert step_up_gait('rug_h_step', 0.15, 'stairs') == 'rug_h_step'


def test_course_step_is_a_box_under_box_tiles(monkeypatch):
    # 3x5_real D real_703: the 20 cm pipe box read course_step (step ~0.12), H-Step, a fall
    from lite3_obstacle_crossing import obstacle_types
    from lite3_obstacle_crossing.obstacle_types import is_step_up, step_up_gait
    monkeypatch.setattr(obstacle_types, 'BOX_TILES', True)
    assert step_up_gait('rug_general', 0.12, 'course_step') == 'rug_general'
    assert is_step_up(0.12, 'course_step')
    monkeypatch.setattr(obstacle_types, 'BOX_TILES', False)
    assert step_up_gait('rug_general', 0.12, 'course_step') == 'rug_h_step'
