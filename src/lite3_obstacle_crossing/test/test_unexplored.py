"""Raised clusters with no entry (an obstacle seen side-on) are reported for the mission to explore."""

import math

import numpy as np

from lite3_obstacle_crossing.geometry import DetectorParams, detect_obstacles
from lite3_obstacle_crossing.unexplored import UnexploredTracker


def _wall_cloud(x0, x1, y, h=0.6, step=0.02):
    """Floor plus the near face of a 60 cm wall running along x at y (seen from y < 0)."""
    fx, fy = np.meshgrid(np.arange(-1, 4, 0.05), np.arange(-1, y, 0.05))
    floor = np.stack([fx.ravel(), fy.ravel(), np.zeros(fx.size)], axis=1)
    wx, wz = np.meshgrid(np.arange(x0, x1, step), np.arange(0.0, h, step))
    wall = np.stack([wx.ravel(), np.full(wx.size, y), wz.ravel()], axis=1)
    top_x, top_y = np.meshgrid(np.arange(x0, x1, step), np.arange(y, y + 0.03, 0.01))
    top = np.stack([top_x.ravel(), top_y.ravel(), np.full(top_x.size, h)], axis=1)
    noise = np.random.default_rng(0).normal(0, 0.003, (len(wall) + len(top), 3))
    return np.concatenate([floor, np.concatenate([wall, top]) + noise])


def test_side_wall_reported_as_rejected():
    rejected = []
    _, cands = detect_obstacles(_wall_cloud(0.5, 2.1, 1.5), np.array([1.3, -1.0]),
                                DetectorParams(), rejected)
    assert cands == []
    assert len(rejected) == 1
    rect, max_h, _ = rejected[0]
    assert 1.2 < 2 * max(rect.half) < 1.8
    assert max_h > 0.5


def test_tracker_merges_and_prunes():
    tr = UnexploredTracker()
    rejected = []
    detect_obstacles(_wall_cloud(0.5, 2.1, 1.5), np.array([1.3, -1.0]), DetectorParams(), rejected)
    for k in range(4):
        tr.update(rejected, float(k))
    assert len(tr.tracks) == 1 and tr.confirmed(tr.tracks[0])
    # a long room wall is not an obstacle to explore
    long_wall = []
    detect_obstacles(_wall_cloud(-1.0, 3.9, 1.5), np.array([1.3, -1.0]), DetectorParams(), long_wall)
    tr2 = UnexploredTracker()
    tr2.update(long_wall, 0.0)
    assert tr2.tracks == []
    # once the box is found from its front, the side cluster goes away
    tr.prune([(1.3, 0.7, math.pi / 2, 1.6, 1.6)])
    assert tr.tracks == []


def test_thin_clusters_dropped_only_when_asked():
    """The Mid-360 path drops wall pieces; the camera path keeps them (box seen side-on)."""
    rejected = []
    detect_obstacles(_wall_cloud(0.5, 2.1, 1.5), np.array([1.3, -1.0]), DetectorParams(), rejected)
    lidar = UnexploredTracker()
    lidar.update(rejected, 0.0, min_thickness=0.30)
    assert lidar.tracks == []
    camera = UnexploredTracker()
    camera.update(rejected, 0.0)
    assert len(camera.tracks) == 1
