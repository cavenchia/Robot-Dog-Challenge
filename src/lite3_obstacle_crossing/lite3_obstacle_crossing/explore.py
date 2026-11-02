"""Exploration targets on the SLAM map (no ROS imports, unit-testable).

The arena has to be explored during the run (no pre-built map). Plain frontier exploration
stalls at exactly the obstacles we care about: the stairs, a terrain cell or a curtain look like
walls in the 2D map, with unexplored space behind them. So the mission picks among three kinds
of targets (see mission_runner `explore`):

  frontier  the edge between free and unknown space on the map, inside the arena bounds
  gateway   a confirmed obstacle we know how to cross (stairs, terrain cell, curtain): crossing
            it opens the space behind it, and scores
  inspect   an obstacle seen only by the LiDAR or too far away to classify: go and look at it
            with the camera

A frontier outside the arena bounds is where the arena opens to the outside: the exit.
"""

from dataclasses import dataclass
import math

import numpy as np

FREE_MAX = 25        # occupancy below this is free (slam_toolbox publishes 0 / 100 / -1)
OCC_MIN = 65


@dataclass
class Grid:
    data: np.ndarray        # (H, W) int: -1 unknown, 0..100
    res: float
    ox: float               # world x, y of cell (0, 0)'s corner
    oy: float

    @classmethod
    def from_msg(cls, msg):
        info = msg.info
        data = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
        return cls(data, info.resolution, info.origin.position.x, info.origin.position.y)

    def xy(self, rows, cols):
        return (self.ox + (np.asarray(cols) + 0.5) * self.res,
                self.oy + (np.asarray(rows) + 0.5) * self.res)

    def cell(self, x, y):
        return int(math.floor((y - self.oy) / self.res)), int(math.floor((x - self.ox) / self.res))


@dataclass
class Frontier:
    centroid: tuple          # (x, y) world
    goal: tuple              # (x, y) a free spot with clearance near it, None if none
    size: float              # length (m)
    facing: float            # yaw from the goal towards the unknown side


@dataclass
class Bounds:
    """Arena outline in the frame of the dog's start pose (x ahead, y left)."""
    start: tuple             # (x, y, yaw) of the start pose in the map
    xmin: float
    xmax: float
    ymin: float
    ymax: float

    def local(self, x, y):
        sx, sy, syaw = self.start
        c, s = math.cos(syaw), math.sin(syaw)
        dx, dy = x - sx, y - sy
        return c * dx + s * dy, -s * dx + c * dy

    def inside(self, x, y, margin=0.0):
        u, v = self.local(x, y)
        return (self.xmin + margin <= u <= self.xmax - margin
                and self.ymin + margin <= v <= self.ymax - margin)

    def outward(self, x, y):
        """Unit vector (map frame) out of the arena through the nearest side."""
        u, v = self.local(x, y)
        d = [(u - self.xmin, (-1.0, 0.0)), (self.xmax - u, (1.0, 0.0)),
             (v - self.ymin, (0.0, -1.0)), (self.ymax - v, (0.0, 1.0))]
        _, (lu, lv) = min(d, key=lambda t: abs(t[0]))
        c, s = math.cos(self.start[2]), math.sin(self.start[2])
        return c * lu - s * lv, s * lu + c * lv


def _shift(mask, di, dj):
    out = np.zeros_like(mask)
    H, W = mask.shape
    out[max(0, di):H + min(0, di), max(0, dj):W + min(0, dj)] = \
        mask[max(0, -di):H + min(0, -di), max(0, -dj):W + min(0, -dj)]
    return out


def dilate(mask, r):
    """Square dilation by r cells."""
    out = mask.copy()
    for _ in range(r):
        grown = out.copy()
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            grown |= _shift(out, di, dj)
        out = grown
    return out


def _clusters(mask):
    """8-connected components of a boolean mask: list of (rows, cols) arrays."""
    rows, cols = np.nonzero(mask)
    todo = set(zip(rows.tolist(), cols.tolist()))
    out = []
    while todo:
        seed = todo.pop()
        stack, members = [seed], [seed]
        while stack:
            i, j = stack.pop()
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    n = (i + di, j + dj)
                    if n in todo:
                        todo.remove(n)
                        stack.append(n)
                        members.append(n)
        m = np.array(members)
        out.append((m[:, 0], m[:, 1]))
    return out


def _split(rows, cols, g: Grid, max_len):
    """Cut a long frontier (it can run round half the map) into pieces about max_len across,
    so each piece's goal is next to it rather than at the middle of a long curve."""
    if len(rows) * g.res <= max_len:
        return [(rows, cols)]
    xs, ys = g.xy(rows, cols)
    keys = np.floor(xs / max_len).astype(int) * 100003 + np.floor(ys / max_len).astype(int)
    return [(rows[keys == k], cols[keys == k]) for k in np.unique(keys)]


def find_frontiers(g: Grid, clearance=0.35, min_size=0.3, goal_search=0.8, max_len=1.5):
    """Frontier clusters with a reachable-looking goal next to each."""
    free = (g.data >= 0) & (g.data < FREE_MAX)
    unknown = g.data < 0
    occ = g.data >= OCC_MIN
    near_unknown = np.zeros_like(free)
    for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        near_unknown |= _shift(unknown, di, dj)
    frontier = free & near_unknown
    r = max(1, int(math.ceil(clearance / g.res)))
    blocked = dilate(occ, r)
    ok_goal = free & ~blocked
    out = []
    pieces = [p for rows, cols in _clusters(frontier) for p in _split(rows, cols, g, max_len)]
    for rows, cols in pieces:
        size = len(rows) * g.res
        if size < min_size:
            continue
        xs, ys = g.xy(rows, cols)
        cx, cy = float(np.mean(xs)), float(np.mean(ys))
        # goal: the free cell with clearance nearest the centroid, within goal_search of it
        k = int(math.ceil(goal_search / g.res))
        ci, cj = g.cell(cx, cy)
        i0, i1 = max(0, ci - k), min(g.data.shape[0], ci + k + 1)
        j0, j1 = max(0, cj - k), min(g.data.shape[1], cj + k + 1)
        sub = ok_goal[i0:i1, j0:j1]
        goal, facing = None, 0.0
        if sub.any():
            ii, jj = np.nonzero(sub)
            gx, gy = g.xy(ii + i0, jj + j0)
            d = np.hypot(gx - cx, gy - cy)
            b = int(np.argmin(d))
            goal = (float(gx[b]), float(gy[b]))
            # face the unknown: from the free side of the frontier towards the unknown side
            uk = unknown[i0:i1, j0:j1]
            if uk.any():
                ui, uj = np.nonzero(uk)
                ux, uy = g.xy(ui + i0, uj + j0)
                near = np.hypot(ux - cx, uy - cy) < 0.5
                if near.any():
                    facing = math.atan2(float(np.mean(uy[near])) - goal[1],
                                        float(np.mean(ux[near])) - goal[0])
        out.append(Frontier((cx, cy), goal, size, facing))
    return out


def path_length(poses):
    p = np.asarray(poses, dtype=float)
    if len(p) < 2:
        return 0.0
    return float(np.sum(np.hypot(np.diff(p[:, 0]), np.diff(p[:, 1]))))


def path_inside(poses, bounds: Bounds, margin=-0.3):
    """A planned path that leaves the arena (planning through unknown space outside the exit)
    is not a way to a target inside it."""
    return all(bounds.inside(x, y, margin) for x, y in poses)


def crosses_through_gap(poses, bounds: Bounds, g: Grid, band=0.3):
    """Does a planned path leave the arena through a seen opening? Where the path first leaves
    the bounds, every map cell along it within `band` of that point must be known free. Through
    the real exit the LiDAR has seen the floor in the gap; a path that only gets out by
    planning through unknown space (a gap between wall segments it never saw, or round the
    outside after the map leaked over a wall while the dog was tilted) crosses unknown cells.
    """
    k = next((i for i, (x, y) in enumerate(poses) if not bounds.inside(x, y)), None)
    if k is None:
        return False
    cx, cy = poses[k]
    H, W = g.data.shape
    for x, y in poses:
        if math.hypot(x - cx, y - cy) > band:
            continue
        i, j = g.cell(x, y)
        if not (0 <= i < H and 0 <= j < W):
            return False
        v = g.data[i, j]
        if v < 0 or v >= FREE_MAX:
            return False
    return True


def near_any(xy, points, r):
    return any(math.hypot(xy[0] - p[0], xy[1] - p[1]) < r for p in points)
