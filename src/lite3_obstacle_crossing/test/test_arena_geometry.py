"""Obstacles in a walled arena: curtains in doorways, terrain cells and stairs between walls."""

import math
import os

import numpy as np
import pytest

from lite3_obstacle_crossing.geometry import DetectorParams, detect_obstacles
from lite3_obstacle_crossing.obstacle_types import load_config

from test_geometry import surface_points, stairs


@pytest.fixture(autouse=True)
def _no_box_tiles(monkeypatch):
    # these stairs models have no handrails: the LITE3_BOX_TILES "no rails, step over 14 cm"
    # rule is tested in test_rail_stairs.py
    from lite3_obstacle_crossing import obstacle_types
    monkeypatch.setattr(obstacle_types, 'BOX_TILES', False)


CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'obstacles.yaml')
RNG = np.random.default_rng(3)


def floor(x0, x1, y0, y1, step=0.03, field=None, origin=(0.0, 0.0)):
    """Floor points, left out under anything in `field` (a sensor never sees the floor there)."""
    xs, ys = np.arange(x0, x1, step), np.arange(y0, y1, step)
    X, Y = np.meshgrid(xs, ys)
    keep = np.ones(X.shape, dtype=bool)
    if field is not None:
        keep = np.isnan(field(X - origin[0], Y - origin[1]))
    return np.stack([X[keep], Y[keep], np.zeros(keep.sum())], 1)


def sheet(x, y0, y1, z0, z1, step=0.015):
    """A vertical sheet at x, from y0 to y1, z0 to z1 (seen from -x)."""
    Y, Z = np.meshgrid(np.arange(y0, y1, step), np.arange(z0, z1, step))
    pts = np.stack([np.full(Y.size, x), Y.ravel(), Z.ravel()], 1)
    return pts + RNG.normal(0, 0.003, pts.shape)


def wall_y(y, x0, x1, h=0.6, step=0.015):
    """A wall along x at y: its face towards the middle and its top."""
    X, Z = np.meshgrid(np.arange(x0, x1, step), np.arange(0.0, h, step))
    face = np.stack([X.ravel(), np.full(X.size, y), Z.ravel()], 1)
    return face + RNG.normal(0, 0.003, face.shape)


def doorway(curtain=True, posts=True, walls=True, bottom=0.45, top=0.65, gap=1.0, x=1.5):
    """Floor, a wall across at x with a gap, posts at the gap, maybe a curtain in the gap."""
    parts = [floor(-1.0, 3.0, -2.0, 2.0, 0.02)]
    for side in (1, -1) if walls else ():
        parts.append(sheet(x, side * gap / 2 if side > 0 else -2.0, 2.0 if side > 0 else -gap / 2,
                           0.0, 0.6))
    if posts:
        for side in (1, -1):
            yc = side * (gap / 2 - 0.035)
            parts.append(sheet(x - 0.035, yc - 0.035, yc + 0.035, 0.0, 1.2))
    if curtain:
        parts.append(sheet(x, -gap / 2 + 0.07, gap / 2 - 0.07, bottom, top))
    return np.vstack(parts)


def test_curtain_in_doorway_found_and_classified():
    _, cands = detect_obstacles(doorway(), np.array([0.0, 0.1]), DetectorParams())
    hanging = [c for c in cands if c.clearance > 0]
    assert len(hanging) == 1
    c = hanging[0]
    assert abs(c.entry_xy[0] - 1.5) < 0.05 and abs(c.entry_xy[1]) < 0.06
    assert abs(c.yaw) < math.radians(5)          # crossing direction: away from the sensor
    assert 0.40 < c.clearance < 0.50
    assert c.entry_step_height == 0.0
    assert load_config(CONFIG).classify(c) == 'curtain'


def test_curtain_seen_from_the_other_side_points_back():
    _, cands = detect_obstacles(doorway(), np.array([3.0, -0.2]), DetectorParams())
    c = [c for c in cands if c.clearance > 0][0]
    assert abs(abs(c.yaw) - math.pi) < math.radians(5)


def test_panel_without_posts_is_not_a_curtain():
    _, cands = detect_obstacles(doorway(posts=False, walls=False), np.array([0.0, 0.0]),
                                DetectorParams())
    assert not [c for c in cands if c.clearance > 0]


def test_rail_between_posts_is_not_a_curtain():
    """A handrail (a 4 cm bar at 0.85 m between two posts, like the stairs' side rails seen
    from the side) hangs over clear floor too, but it is no cloth to push through."""
    _, cands = detect_obstacles(doorway(walls=False, bottom=0.85, top=0.89), np.array([0.0, 0.1]),
                                DetectorParams())
    assert not [c for c in cands if c.clearance > 0]


def test_panel_down_to_the_floor_is_a_wall_not_a_curtain():
    _, cands = detect_obstacles(doorway(bottom=0.0), np.array([0.0, 0.1]), DetectorParams())
    assert cands == []


def test_low_hanging_panel_is_blocked_not_unknown():
    """Something hanging too low to pass under, between posts, is never crossed."""
    _, cands = detect_obstacles(doorway(bottom=0.26, top=0.5), np.array([0.0, 0.1]),
                                DetectorParams())
    cfg = load_config(CONFIG)
    types = [cfg.classify(c) for c in cands]
    assert 'unknown' not in types
    for c in cands:
        if cfg.classify(c) == 'blocked':
            assert cfg.plan('blocked', c.depth, c.entry_step_height) == []


def cell(kind):
    """A terrain cell 1.6 m deep, 1.9 m wide: raised floor (6 cm) with slats or a pipe, and
    40 cm OSB side walls, in a corridor between 60 cm arena walls."""
    def f(u, v):
        out = np.full(u.shape, np.nan)
        inside = (u >= 0) & (u <= 1.6) & (np.abs(v) <= 0.95)
        out[inside] = 0.06
        if kind == 'slats':
            for k in range(5):
                u0 = 0.25 + 0.30 * k
                out[inside & (u >= u0) & (u < u0 + 0.09)] = 0.105
        elif kind == 'diag':        # a mat with 45 deg slats (Gazebo arena's third fill)
            out[inside] = 0.07
            m = inside & (u > 0.15) & (u < 1.45)
            out[m & (((u - v) / math.sqrt(2)) % 0.35 < 0.045)] = 0.115
        elif kind == 'pipe':
            r = 0.055
            d = np.abs(u - 0.8)
            m = inside & (d < r)
            out[m] = 0.06 + r + np.sqrt(np.maximum(r * r - d[m] ** 2, 0))
        out[inside & (np.abs(v) > 0.93)] = 0.40
        out[(u >= -1.0) & (u <= 2.6) & (np.abs(v) > 0.95) & (np.abs(v) <= 1.0)] = 0.60
        return out
    return f


def board_faces(origin, step=0.01):
    """Points on the inner faces of a terrain cell's side boards, as a depth camera sees them
    (a vertical face gives as many points as the floor in front of it)."""
    u, z = np.meshgrid(np.arange(0.0, 1.6, step), np.arange(0.07, 0.40, step))
    u, z = u.ravel(), z.ravel()
    return np.vstack([np.stack([u + origin[0], np.full(u.shape, sgn * 0.93) + origin[1], z], 1)
                      for sgn in (1.0, -1.0)])


@pytest.mark.parametrize('kind,faces', [('slats', False), ('pipe', False), ('flat', False),
                                        ('diag', False),
                                        ('pipe', True), ('slats', True)])
def test_terrain_cell_between_walls(kind, faces):
    origin = (1.0, 0.0)
    pts = np.vstack([floor(-1.0, 3.0, -1.0, 1.0, 0.03, cell(kind), origin),
                     surface_points(cell(kind), np.arange(-0.6, 2.0, 0.015),
                                    np.arange(-1.0, 1.0, 0.015), 0.0, origin)]
                    + ([board_faces(origin)] if faces else []))
    _, cands = detect_obstacles(pts, np.array([0.0, 0.0]), DetectorParams())
    assert len(cands) == 1
    c = cands[0]
    assert abs(c.entry_xy[0] - origin[0]) < 0.05 and abs(c.entry_xy[1]) < 0.3
    assert abs(c.yaw) < math.radians(4)
    assert 0.04 < c.entry_step_height < 0.09
    assert 1.6 < c.face_width < 1.95            # the low part only, not the arena walls
    assert c.max_height > 0.35                  # the walls count for its height
    # a flat raised floor is crossed like the course edge: step up, then stop and look again
    assert load_config(CONFIG).classify(c) == ('course_step' if kind == 'flat' else 'terrain_cell')


def test_stairs_with_filler_walls_touching():
    """Stairs across a corridor, blocks from the posts to the walls: still the stairs."""
    def f(u, v):
        out = stairs(u, v)
        filler = (u >= 0.15) & (u <= 0.35) & (np.abs(v) >= 0.43) & (np.abs(v) <= 1.0)
        out[filler] = 0.6
        return out
    origin = (1.2, 0.0)
    # the fillers as a sensor below their tops sees them: their faces, not their tops
    faces = [sheet(1.35, 0.43, 1.0, 0.0, 0.6), sheet(1.35, -1.0, -0.43, 0.0, 0.6)]
    pts = np.vstack([floor(-1.0, 3.0, -1.0, 1.0, 0.03, f, origin),
                     surface_points(stairs, np.arange(-0.02, 0.52, 0.015),
                                    np.arange(-1.0, 1.0, 0.015), 0.0, origin)] + faces)
    _, cands = detect_obstacles(pts, np.array([0.2, 0.0]), DetectorParams())
    assert len(cands) == 1
    c = cands[0]
    assert np.hypot(*(c.entry_xy - origin)) < 0.06
    assert load_config(CONFIG).classify(c) == 'stairs'


def test_curtain_in_a_gazebo_depth_cloud():
    """A depth-camera cloud captured in Gazebo, 2.2 m in front of a curtain in a 1 m doorway
    (cloth from 45 cm up, map frame, floor at z = -0.30). The camera sees the floor behind the
    curtain only through the gap under it, and hardly any floor in the cloth's own cells."""
    d = np.load(os.path.join(os.path.dirname(__file__), 'data', 'gz_curtain_camera.npz'))
    _, cands = detect_obstacles(d['points'], d['sensor'][:2], DetectorParams())
    cfg = load_config(CONFIG)
    curtains = [c for c in cands if cfg.classify(c) == 'curtain']
    assert len(curtains) == 1 and len(cands) == 1
    c = curtains[0]
    assert abs(c.entry_xy[0]) < 0.08 and abs(c.entry_xy[1]) < 0.05
    assert abs(abs(c.yaw) - math.pi) < math.radians(5)        # crossing away from the camera
    assert 0.40 < c.clearance < 0.50


def test_curtain_seen_from_close_by_only_its_bottom_in_view():
    """From ~1 m the camera's view ends ~8 cm above the cloth's bottom edge: the posts are cut
    off at the same height. Still a curtain (a rail would have its posts showing above it)."""
    pts = doorway(walls=True)
    pts = pts[pts[:, 2] <= 0.53]          # everything above the view's top edge is missing
    _, cands = detect_obstacles(pts, np.array([0.5, 0.0]), DetectorParams())
    cfg = load_config(CONFIG)
    assert [cfg.classify(c) for c in cands].count('curtain') == 1


def test_wall_seen_over_a_cell_board_is_not_a_curtain():
    """A wall seen over a terrain cell's 45 cm side board shows only its top: no curtain."""
    pts = np.vstack([floor(-1.0, 1.0, -2.0, 2.0, 0.02), floor(2.1, 3.0, -2.0, 2.0, 0.02),
                     sheet(1.0, -0.55, 0.55, 0.0, 0.45),        # the cell's side board
                     sheet(2.0, -0.55, 0.55, 0.36, 0.6),        # the wall's top above it
                     sheet(2.0, -2.0, -0.55, 0.0, 0.6),         # and all of it either side
                     sheet(2.0, 0.55, 2.0, 0.0, 0.6)])
    _, cands = detect_obstacles(pts, np.array([0.0, 0.0]), DetectorParams(hang_occluder_dist=0))
    assert [c for c in cands if c.clearance > 0]                # looked like one before
    _, cands = detect_obstacles(pts, np.array([0.0, 0.0]), DetectorParams())
    assert not [c for c in cands if c.clearance > 0]
