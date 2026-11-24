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
import os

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
        # outside: the side it is furthest out of. Nearest by abs() sent the dog sideways along
        # the outline from a point just past the top corner (mixed course 17)
        _, (lu, lv) = min(d, key=lambda t: t[0]) if min(t[0] for t in d) < 0 else \
            min(d, key=lambda t: abs(t[0]))
        c, s = math.cos(self.start[2]), math.sin(self.start[2])
        return c * lu - s * lv, s * lu + c * lv


def outward_sides(bounds: Bounds, x, y, near=0.6):
    """Unit vectors (map frame) out through every side of the outline within near of (x, y)
    (two at a corner), nearest first."""
    u, v = bounds.local(x, y)
    d = [(abs(u - bounds.xmin), (-1.0, 0.0)), (abs(bounds.xmax - u), (1.0, 0.0)),
         (abs(v - bounds.ymin), (0.0, -1.0)), (abs(bounds.ymax - v), (0.0, 1.0))]
    c, s = math.cos(bounds.start[2]), math.sin(bounds.start[2])
    return [(c * lu - s * lv, s * lu + c * lv) for dd, (lu, lv) in sorted(d) if dd <= near]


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
    # slam_toolbox's map ends where nothing was seen yet: free cells on its edge are frontiers
    # too (challenge course 9: past the stairs the map ended 0.5 m ahead of the dog, and with
    # no unknown cell beyond it explore found nothing and stopped at 40 s)
    g = Grid(np.pad(g.data, 2, constant_values=-1), g.res, g.ox - 2 * g.res, g.oy - 2 * g.res)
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


def gap_share(poses, bounds: Bounds, g: Grid, band=0.3):
    """Where a path first leaves the bounds: (share of map cells within band of that point
    and outside the bounds that are known free, any cell within band occupied). The cells
    inside are left out of the share: the dog has seen its own side of the wall anyway.
    None if it never leaves."""
    k = next((i for i, (x, y) in enumerate(poses) if not bounds.inside(x, y)), None)
    if k is None:
        return None
    cx, cy = poses[k]
    H, W = g.data.shape
    n = free = 0
    occ = False
    for x, y in poses:
        if math.hypot(x - cx, y - cy) > band:
            continue
        i, j = g.cell(x, y)
        n += not bounds.inside(x, y)
        if not (0 <= i < H and 0 <= j < W):
            continue
        v = g.data[i, j]
        if v >= OCC_MIN:
            # the gap's own edges are within band of a route that leaves near one side
            occ = occ or math.hypot(x - cx, y - cy) < 0.15
        elif 0 <= v < FREE_MAX and not bounds.inside(x, y):
            free += 1
    return (free / n if n else 0.0), occ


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
    # and the opening is as wide as a doorway along the outline: a map leaked over an outer
    # wall (the dog tilted on a cell) left 0.2-0.4 m "gaps" in side walls, taken as the way
    # out four times in 4x6c rounds 125-127 (513, 517, 518)
    ox, oy = bounds.outward(cx, cy)
    tx, ty = -oy, ox
    for k in (-0.35, -0.2, 0.2, 0.35):
        i, j = g.cell(cx + k * tx, cy + k * ty)
        if not (0 <= i < H and 0 <= j < W):
            return False
        v = g.data[i, j]
        if v < 0 or v >= FREE_MAX:
            return False
    return True


def near_any(xy, points, r):
    return any(math.hypot(xy[0] - p[0], xy[1] - p[1]) < r for p in points)


# ---------------------------------------------------------------- barriers the camera never faced
# A curtain is a wall to the LiDAR scan, so SLAM closes the doorway and leaves no frontier: the
# room behind it is unknown, but nothing on the map says "go here". The detector only calls it a
# curtain once the camera has seen it from the front (its width and the floor behind it). When
# the dog only ever passed it side-on (Gazebo walled arena 3: walked up the corridor beside the
# curtain, then exploration ended with nothing left), it is never crossed and the exit behind it
# is never found. So before giving up, look squarely at every bit of wall that has unknown space
# right behind it and that the camera has not faced yet.

@dataclass
class Barrier:
    centroid: tuple          # (x, y) world, on the wall
    normal: tuple            # unit (x, y) from the wall towards the known free side
    size: float              # length (m)
    two_sided: bool = False  # either side may be the one to look from (a phantom wall)


def unseen_barriers(g: Grid, bounds: Bounds, views, inner_margin=0.4, band=0.3, min_size=0.4,
                    max_len=1.2, fov_deg=70.0, rng=(0.9, 2.8), unknown_behind=True):
    """Wall cells inside the arena with free space on one side and unknown on the other, that
    no pose in `views` [(x, y, yaw)] looked at squarely (within fov_deg/2 of the heading, at a
    range in rng, with a clear line of sight). Closer than about 0.9 m doesn't count: the camera
    then sees too little of a curtain (its width, the posts) for the detector to label it; in
    Gazebo arena 3 the dog stood at a frontier right next to the curtain, facing it, and the
    detector never called it a curtain. The outline itself (within inner_margin of the
    bounds) is left out: unknown behind it is outside the arena. unknown_behind=False: every
    wall piece with free floor on one side (to scan the walls for QR codes and scenes).
    Returns [Barrier], longest first.
    """
    free = (g.data >= 0) & (g.data < FREE_MAX)
    unknown = g.data < 0
    occ = g.data >= OCC_MIN
    r = max(1, int(round(band / g.res)))
    cand = occ & dilate(free, r)
    if unknown_behind:
        cand &= dilate(unknown, r)
    if not cand.any():
        return []
    rows, cols = np.nonzero(cand)
    xs, ys = g.xy(rows, cols)
    inside = np.array([bounds.inside(x, y, inner_margin) for x, y in zip(xs, ys)], dtype=bool)
    keep = np.zeros_like(cand)
    keep[rows[inside], cols[inside]] = True
    out = []
    pieces = [p for rr, cc in _clusters(keep) for p in _split(rr, cc, g, max_len)]
    for rr, cc in pieces:
        size = len(rr) * g.res
        if size < min_size:
            continue
        px, py = g.xy(rr, cc)
        cx, cy = float(np.mean(px)), float(np.mean(py))
        # normal: towards the free cells near the wall piece
        k = int(math.ceil(0.6 / g.res))
        ci, cj = g.cell(cx, cy)
        i0, i1 = max(0, ci - k), min(g.data.shape[0], ci + k + 1)
        j0, j1 = max(0, cj - k), min(g.data.shape[1], cj + k + 1)
        fi, fj = np.nonzero(free[i0:i1, j0:j1])
        if len(fi) == 0:
            continue
        fx, fy = g.xy(fi + i0, fj + j0)
        nx, ny = float(np.mean(fx)) - cx, float(np.mean(fy)) - cy
        n = math.hypot(nx, ny)
        if n < 1e-6:
            continue
        nx, ny = nx / n, ny / n
        if faced(g, (cx, cy), (nx, ny), views, fov_deg, rng):
            continue
        out.append(Barrier((cx, cy), (nx, ny), size))
    return sorted(out, key=lambda b: -b.size)


def faced(g: Grid, point, normal, views, fov_deg=70.0, rng=(0.9, 2.8), max_incidence_deg=60.0):
    """Has any view [(x, y, yaw)] looked at `point` from its free side (along `normal`), roughly
    head-on, in range, with nothing on the map in between?"""
    if not views:
        return False
    v = np.asarray(views, dtype=float)
    dx, dy = point[0] - v[:, 0], point[1] - v[:, 1]
    d = np.hypot(dx, dy)
    bearing = np.arctan2(dy, dx) - v[:, 2]
    bearing = np.abs(np.arctan2(np.sin(bearing), np.cos(bearing)))
    # from the free side, and not at a grazing angle to the wall
    cos_inc = -(dx * normal[0] + dy * normal[1]) / np.maximum(d, 1e-6)
    ok = ((d >= rng[0]) & (d <= rng[1]) & (bearing <= math.radians(fov_deg / 2))
          & (cos_inc >= math.cos(math.radians(max_incidence_deg))))
    for i in np.nonzero(ok)[0]:
        if line_of_sight(g, (v[i, 0], v[i, 1]), point, stop_short=0.15):
            return True
    return False


def line_of_sight(g: Grid, a, b, stop_short=0.15):
    """No occupied cell on the segment a -> b, except within stop_short of b."""
    d = math.hypot(b[0] - a[0], b[1] - a[1])
    n = int(d / (g.res * 0.5)) + 1
    H, W = g.data.shape
    for t in np.linspace(0.0, max(0.0, d - stop_short) / max(d, 1e-9), n):
        i, j = g.cell(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
        if 0 <= i < H and 0 <= j < W and g.data[i, j] >= OCC_MIN:
            return False
    return True


def phantom_walls(g: Grid, cost: Grid, bounds: Bounds, views, inner_margin=0.4, wall_gap=0.15,
                  min_size=0.3, max_len=1.2, lethal=100, fov_deg=70.0, rng=(0.9, 2.8)):
    """Things the costmap calls lethal where the SLAM map is free: the scan slice (body height)
    went under or over them, the 3D clouds did not. A hanging curtain is exactly this (Gazebo
    walled arena 3: the scan saw the room behind the curtain, Nav2 had no path into it, and the
    dog only ever saw the curtain side-on, so the detector never labelled it). Low obstacles are
    too; the caller drops the ones already typed. Pieces that no view in `views` faced squarely
    from either side, as [Barrier] with two_sided=True and the normal across the piece."""
    H, W = g.data.shape
    rows, cols = np.nonzero((g.data >= 0) & (g.data < FREE_MAX))
    if len(rows) == 0:
        return []
    xs, ys = g.xy(rows, cols)
    ci = np.floor((ys - cost.oy) / cost.res).astype(int)
    cj = np.floor((xs - cost.ox) / cost.res).astype(int)
    ok = (ci >= 0) & (ci < cost.data.shape[0]) & (cj >= 0) & (cj < cost.data.shape[1])
    hit = np.zeros(len(rows), dtype=bool)
    hit[ok] = cost.data[ci[ok], cj[ok]] >= lethal
    mask = np.zeros((H, W), dtype=bool)
    mask[rows[hit], cols[hit]] = True
    # next to a real wall it is only the two maps not lining up
    mask &= ~dilate(g.data >= OCC_MIN, max(1, int(round(wall_gap / g.res))))
    out = []
    for rr, cc in (p for r_, c_ in _clusters(mask) for p in _split(r_, c_, g, max_len)):
        px, py = g.xy(rr, cc)
        size = float(math.hypot(np.ptp(px), np.ptp(py))) + g.res     # across the piece
        if size < min_size:
            continue
        px, py = g.xy(rr, cc)
        cx, cy = float(np.mean(px)), float(np.mean(py))
        if not bounds.inside(cx, cy, inner_margin):
            continue
        if len(rr) >= 3:
            w, v = np.linalg.eigh(np.cov(np.vstack([px - cx, py - cy])))
            ax, ay = float(v[0, 1]), float(v[1, 1])       # major axis
        else:
            ax, ay = 1.0, 0.0
        nx, ny = -ay, ax
        if faced(g, (cx, cy), (nx, ny), views, fov_deg, rng) or \
                faced(g, (cx, cy), (-nx, -ny), views, fov_deg, rng):
            continue
        out.append(Barrier((cx, cy), (nx, ny), size, two_sided=True))
    return sorted(out, key=lambda b: -b.size)


def free_distance(g: Grid, x, y, yaw, skip=0.35, max_range=4.0, half_width=0.15):
    """How far the map is clear straight ahead of (x, y, yaw): distance to the first occupied
    cell in a strip half_width either side of the line, ignoring the first `skip` m (the dog
    itself). max_range if nothing is hit. Unknown cells count as clear."""
    c, s = math.cos(yaw), math.sin(yaw)
    H, W = g.data.shape
    step = g.res * 0.5
    d = skip
    while d <= max_range:
        for off in (-half_width, 0.0, half_width):
            px, py = x + d * c - off * s, y + d * s + off * c
            i, j = g.cell(px, py)
            if 0 <= i < H and 0 <= j < W and g.data[i, j] >= OCC_MIN:
                return d
        d += step
    return max_range


def turn_sweep_clear(g: Grid, x, y, yaw, dyaw, half_len, half_wid, margin=0.03, step_deg=5.0):
    """Does the body rectangle (half_len x half_wid + margin), turning on the spot at (x, y)
    from yaw by dyaw, stay off every occupied map cell all the way round? Unknown counts as
    clear, as in free_distance."""
    r = math.hypot(half_len, half_wid) + margin + g.res
    H, W = g.data.shape
    i0, j0 = g.cell(x - r, y - r)
    i1, j1 = g.cell(x + r, y + r)
    i0, j0, i1, j1 = max(0, i0), max(0, j0), min(H - 1, i1), min(W - 1, j1)
    if i1 < i0 or j1 < j0:
        return True
    rows, cols = np.nonzero(g.data[i0:i1 + 1, j0:j1 + 1] >= OCC_MIN)
    if len(rows) == 0:
        return True
    px, py = g.xy(rows + i0, cols + j0)
    dx, dy = px - x, py - y
    n = max(1, int(math.ceil(abs(math.degrees(dyaw)) / step_deg)))
    for k in range(n + 1):
        a = yaw + dyaw * k / n
        c, s = math.cos(a), math.sin(a)
        u, v = c * dx + s * dy, -s * dx + c * dy
        if np.any((np.abs(u) <= half_len + margin) & (np.abs(v) <= half_wid + margin)):
            return False
    return True


def open_run_across(g: Grid, x, y, ox, oy, span=1.0, reach=1.3, step=0.05):
    """Standing at (x, y) facing out (ox, oy): the open run of the wall ahead, found on the map
    itself rather than at the outline (which drifts from the map). At offsets t along the wall
    (-span..span, + to the left of out), a ray straight out is open when nothing occupied is
    within reach. Returns (t_lo, t_hi) of the open run at or nearest t = 0, or None."""
    tx, ty = -oy, ox
    yaw = math.atan2(oy, ox)
    n = int(round(span / step))
    ts = [k * step for k in range(-n, n + 1)]
    opn = [free_distance(g, x + t * tx, y + t * ty, yaw, skip=0.0, max_range=reach,
                         half_width=0.0) >= reach - 1e-6 for t in ts]
    runs, start = [], None
    for k, o in enumerate(opn + [False]):
        if o and start is None:
            start = k
        elif not o and start is not None:
            runs.append((ts[start], ts[k - 1]))
            start = None
    if not runs:
        return None
    return min(runs, key=lambda r: 0.0 if r[0] <= 0.0 <= r[1] else min(abs(r[0]), abs(r[1])))


def gap_centre(g: Grid, x, y, ox, oy, **kw):
    """The middle of the open stretch of the outline through (x, y) (see gap_stretch)."""
    return gap_stretch(g, x, y, ox, oy, **kw)[:2]


def gap_stretch(g: Grid, x, y, ox, oy, search=0.3, extent=1.5, band=0.3, step=0.05,
                seen=False, bounds=None, corner=0.1):
    """The middle of the open stretch of the outline through (x, y), outward (ox, oy): the
    plan's crossing point is often at the gap's wall end (4x6b rounds 62-63 seed 508: "leaving
    at (3.0,6.0)" with the wall ending at x = 3.0, Nav2 "no progress" every time). Open means no
    occupied cell within band either side of the outline (seen: and the outline cell itself
    known free floor). Returns (x, y, width of the open stretch); (x, y, 0) if (x, y) isn't
    open."""
    tx, ty = -oy, ox
    H, W = g.data.shape
    side = None
    if bounds is not None:
        # with the bounds: the stretch ends at the side's own corners (+ corner m). A gap in
        # the corner ran on past it into the open hall and read 1.9 m, "wall missing", and the
        # real exit was rejected (4x6b_boards round 159 seed 514)
        c, s_ = math.cos(bounds.start[2]), math.sin(bounds.start[2])
        lu = c * ox + s_ * oy
        side = (1, bounds.ymin, bounds.ymax) if abs(lu) > 0.7 else (0, bounds.xmin, bounds.xmax)

    def open_at(k):
        px, py = x + k * step * tx, y + k * step * ty
        if side is not None:
            t = bounds.local(px, py)[side[0]]
            if not side[1] - corner <= t <= side[2] + corner:
                return False
        if seen:
            i, j = g.cell(px, py)
            if not (0 <= i < H and 0 <= j < W and 0 <= g.data[i, j] < FREE_MAX):
                return False
        d = -band
        while d <= band:
            i, j = g.cell(px + d * ox, py + d * oy)
            if 0 <= i < H and 0 <= j < W and g.data[i, j] >= OCC_MIN:
                return False
            d += g.res * 0.5
        return True

    m = int(round(search / step))
    near = next((k for k in sorted(range(-m, m + 1), key=abs) if open_at(k)), None)
    if near is None:
        return x, y, 0.0
    n = int(round(extent / step))
    lo = hi = near
    while lo - 1 >= -n and open_at(lo - 1):
        lo -= 1
    while hi + 1 <= n and open_at(hi + 1):
        hi += 1
    mid = (lo + hi) / 2.0 * step
    return x + mid * tx, y + mid * ty, (hi - lo + 1) * step


# the floor round the dog the LiDAR never sees (15 deg down from 12.5 cm up: no hits on the floor
# nearer than ~1.3 m). An unknown map cell that close to the dog is taken as floor, a wall cell
# never: the real dog's line-up spots in the start cell were "not seen floor" every time
# (box_one triangles, 24 Nov, launch_20261124-174840 and -180130). LITE3_FLOOR_BLIND_R=0 is off
FLOOR_BLIND_R = float(os.environ.get('LITE3_FLOOR_BLIND_R', '1.3') or 0.0)


def seen_free(g: Grid, patch_i, patch_j, k, near=None):
    """Is the (2k+1)^2 patch round map cell (patch_i, patch_j) free floor: seen free, or unknown
    within FLOOR_BLIND_R of near=(x, y) (the dog)?"""
    patch = g.data[patch_i - k:patch_i + k + 1, patch_j - k:patch_j + k + 1]
    if np.all((patch >= 0) & (patch < FREE_MAX)):
        return True
    if near is None or FLOOR_BLIND_R <= 0 or np.any(patch >= FREE_MAX):
        return False
    cx, cy = g.xy(patch_i, patch_j)
    return math.hypot(cx - near[0], cy - near[1]) <= FLOOR_BLIND_R


def free_standoff(g: Grid, x, y, yaw, want, least, r=0.15, step=0.05, near=None):
    """The largest line-up distance from want down to least whose spot (x, y, yaw facing in)
    is seen free floor within r on the map, or None. In a dense grid the full standoff lands in
    the cell behind, often terrain or a wall (4x5 round 22: 'line-up spot is not free floor'
    then a 60 s timeout, in most runs)."""
    c, s = math.cos(yaw), math.sin(yaw)
    k = max(1, int(round(r / g.res)))
    H, W = g.data.shape
    d = want
    while d >= least - 1e-6:
        i, j = g.cell(x - d * c, y - d * s)
        if k <= i < H - k and k <= j < W - k and seen_free(g, i, j, k, near):
            return d
        d -= step
    return None


def fit_standoff(g: Grid, x, y, yaw, want, least, robot_length, margin=0.05):
    """Line-up distance in front of an entry (x, y, yaw facing in) that keeps the dog's tail off
    the wall behind: want if there is room, less down to `least`, None if not even that fits.
    0.85 m put the tail in the wall of a 1.0 m cell entered round a corner (mixed course 4)."""
    behind = free_distance(g, x, y, yaw + math.pi, skip=0.05, max_range=want + robot_length,
                           half_width=0.2)
    fit = behind - robot_length / 2 - margin
    if fit < least - 1e-6:
        return None
    return min(want, fit)


def grid_route(g: Grid, start, goal, clearance=0.27, step=0.10, unknown_cost=8.0,
               goal_tol=0.3):
    """A route on the SLAM map from start to goal (x, y), for where Nav2 has none: terrain
    cells are free on the SLAM map (its slice starts 30 cm up) but blocked on Nav2's costmap.
    A* on a `step` m grid over cells with no wall within `clearance`; unknown cells cost
    `unknown_cost` times as much. Returns waypoints [(x, y), ...] (straight runs merged, the
    goal last; the start left out), or None."""
    import heapq
    k = max(1, int(round(step / g.res)))
    H, W = g.data.shape
    h2, w2 = H // k, W // k
    if h2 < 2 or w2 < 2:
        return None
    blk = g.data[:h2 * k, :w2 * k].reshape(h2, k, w2, k)
    occ = (blk >= OCC_MIN).any(axis=(1, 3))
    unk = (blk < 0).all(axis=(1, 3))
    r = int(math.ceil(clearance / (g.res * k)))
    blocked = dilate(occ, r)
    res = g.res * k

    def cell(x, y):
        return int(math.floor((y - g.oy) / res)), int(math.floor((x - g.ox) / res))

    def xy(i, j):
        return g.ox + (j + 0.5) * res, g.oy + (i + 0.5) * res

    s, t = cell(*start), cell(*goal)
    if not (0 <= s[0] < h2 and 0 <= s[1] < w2 and 0 <= t[0] < h2 and 0 <= t[1] < w2):
        return None
    # the dog may stand within clearance of a wall (after a crossing): free its own spot, and
    # the cells within clearance of it that hold no wall, so it can step away. Freeing only
    # its own spot left B tr83 t2 (pin 5eddbf8) at the foot of the stairs in the exit cell
    # with "no route on the SLAM map" to anywhere, 300 s, the exit 1 m ahead
    blocked[s] = False
    ii, jj = np.ogrid[:h2, :w2]
    near = (ii - s[0]) ** 2 + (jj - s[1]) ** 2 <= r * r
    blocked &= ~(near & ~occ)
    tol = max(1, int(goal_tol / res))
    moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
    best = {s: 0.0}
    came = {}
    q = [(0.0, s)]
    end = None
    while q:
        f, c = heapq.heappop(q)
        if abs(c[0] - t[0]) <= tol and abs(c[1] - t[1]) <= tol and not blocked[c]:
            end = c
            break
        gc = best[c]
        for di, dj, w in moves:
            n = (c[0] + di, c[1] + dj)
            if not (0 <= n[0] < h2 and 0 <= n[1] < w2) or blocked[n]:
                continue
            ng = gc + w * (unknown_cost if unk[n] else 1.0)
            if ng < best.get(n, 1e18):
                best[n] = ng
                came[n] = c
                heapq.heappush(q, (ng + math.hypot(n[0] - t[0], n[1] - t[1]), n))
    if end is None:
        return None
    cells = [end]
    while cells[-1] != s:
        cells.append(came[cells[-1]])
    cells.reverse()

    # straight legs may shave the inflation by a cell (the A* steps hug it)
    near = dilate(occ, max(0, r - 1))

    def clear(a, b):
        n = max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2 + 1
        for u in np.linspace(0.0, 1.0, n):
            i, j = int(round(a[0] + u * (b[0] - a[0]))), int(round(a[1] + u * (b[1] - a[1])))
            if near[i, j] and (i, j) != s:
                return False
        return True
    # string pulling: from each kept cell, on to the farthest cell in plain line of sight
    keep, k0 = [], 0
    while k0 < len(cells) - 1:
        k1 = len(cells) - 1
        while k1 > k0 + 1 and not clear(cells[k0], cells[k1]):
            k1 -= 1
        keep.append(cells[k1])
        k0 = k1
    return [xy(*c) for c in keep]


def seen_exit_gap(g: Grid, bounds: Bounds, exits, min_w=0.5):
    """Is any of the open areas outside the bounds behind an opening in the outline at least
    min_w wide whose floor the LiDAR has seen? From each, back in along the outward normal to
    the outline. Open floor seen through the joints between wall boards doesn't count."""
    for ex, ey in exits:
        ox, oy = bounds.outward(ex, ey)
        x, y, k = ex, ey, 0
        while not bounds.inside(x, y) and k < 80:
            x, y, k = x - 0.05 * ox, y - 0.05 * oy, k + 1
        if k >= 80:
            continue
        # the narrowest seen-free run from just inside the line to 0.3 m out: the bounds sit
        # a little off the real wall, and the floor in front of a wall is wide open
        # and a wall-only run as wide: floor seen through the board joints of a side wall
        # made 516 head out with the stairs unseen (4x6b_boards round 147)
        ws = [min(gap_stretch(g, x + k * ox, y + k * oy, ox, oy, band=0.05, seen=sn,
                              bounds=bounds)[2]
                  for k in (-0.2, -0.1, 0.0, 0.1, 0.2, 0.3)) for sn in (True, False)]
        # wider than a cell at its narrowest: wall missing from the map, not the one-cell exit
        # (511 headed out with the stairs unseen, 4x6b_boards round 149)
        near = min(gap_stretch(g, x + k * ox, y + k * oy, ox, oy, band=0.05, bounds=bounds)[2]
                   for k in (-0.1, 0.0, 0.1))
        if min(ws) >= min_w and near <= 1.4:
            return True
    return False


class CellMap:
    """The course as a grid of cells (caven 2026-11-14: explore cell by cell, depth-first).
    Remembers which cells the dog has stood in and when it was last in each, so a target in an
    unvisited cell next to the most recently visited one is the next branch, and once a branch
    ends the deepest junction with an untried neighbour comes next (backtracking)."""

    def __init__(self, bounds: Bounds, cell=None):
        self.bounds = bounds
        if cell is None:
            # the start sits in the middle of its cell: xmin = -half a cell
            cell = -2.0 * bounds.xmin if bounds.xmin < -0.2 else 1.1
        self.cell = cell
        self.ni = max(1, int(round((bounds.xmax - bounds.xmin) / cell)))
        self.nj = max(1, int(round((bounds.ymax - bounds.ymin) / cell)))
        self.last = {}           # (i, j) -> visit number of the last time the dog was in it
        self.first = {}          # (i, j) -> visit number of the first time
        self.n = 0
        self.current = None

    def of(self, x, y):
        """Cell (i, j) of a map point, or None outside the outline."""
        u, v = self.bounds.local(x, y)
        i = int(math.floor((u - self.bounds.xmin) / self.cell))
        j = int(math.floor((v - self.bounds.ymin) / self.cell))
        if 0 <= i < self.ni and 0 <= j < self.nj:
            return i, j
        return None

    def visit(self, x, y):
        """The dog is at (x, y). True if that is a cell it has never stood in."""
        c = self.of(x, y)
        if c is None or c == self.current:
            return False
        self.current = c
        self.n += 1
        new = c not in self.first
        if new:
            self.first[c] = self.n
        self.last[c] = self.n
        return new

    def neighbours(self, c):
        i, j = c
        return [(i + di, j + dj) for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1))
                if 0 <= i + di < self.ni and 0 <= j + dj < self.nj]

    def far(self, c):
        """Cells (Manhattan) from the start cell."""
        s = self.of(*self.bounds.start[:2])
        return 0 if s is None or c is None else abs(c[0] - s[0]) + abs(c[1] - s[1])

    def dist(self, c):
        """Straight-line distance in cells from the start cell (caven 2026-11-21: at a junction
        the cell further from the start by distance, not by rows, is the pull)."""
        s = self.of(*self.bounds.start[:2])
        if s is None or c is None:
            return 0.0
        return math.hypot(c[0] - s[0], c[1] - s[1])

    def ahead(self, c):
        """Cells from the start cell along the direction with the most course (cells) beyond
        the start, from the bounds. No claim about where the exit or the stairs are (caven
        2026-11-21): it only points the far-reaching pulls at the bigger unexplored part."""
        s = self.of(*self.bounds.start[:2])
        if s is None or c is None:
            return 0
        axis, sign = self.ahead_axis(s)
        return sign * (c[axis] - s[axis])

    def ahead_axis(self, s=None):
        """(axis, sign) of ahead(): the side of the start with the most cells. A tie (a start
        mid-wall or in a T-junction) goes to the way the dog faces at the start, then its
        left, then its right, then behind it."""
        if s is None:
            s = self.of(*self.bounds.start[:2])
        if s is None:
            return 0, 1
        room = [(self.ni - 1 - s[0], 3, 0, 1), (s[0], 0, 0, -1),
                (self.nj - 1 - s[1], 2, 1, 1), (s[1], 1, 1, -1)]
        _, _, axis, sign = max(room)
        return axis, sign

    def along(self, x, y):
        """Metres from the start along ahead()'s axis and sign, or None
        when the start is off the grid."""
        s = self.of(*self.bounds.start[:2])
        if s is None:
            return None
        axis, sign = self.ahead_axis(s)
        uv = self.bounds.local(x, y)
        su = self.bounds.local(*self.bounds.start[:2])
        return sign * (uv[axis] - su[axis])

    def on_outline(self, c):
        return c is not None and (c[0] in (0, self.ni - 1) or c[1] in (0, self.nj - 1))

    def adjust(self, c, branch=1.5, revisit=3.0):
        """Cost change (m) for a target leading into cell c, and why:
        - an unvisited cell next to the dog's own cell: -branch (carry on down this branch)
        - an unvisited cell next to an earlier visited cell: less, the more recently that cell
          was visited the more (the deepest junction with an untried way first)
        - a cell already visited: +revisit (never walk explored cells again but to backtrack)"""
        if c is None or self.n == 0:
            return 0.0, 'none'
        if c in self.last:
            return (0.0, 'here') if c == self.current else (revisit, 'revisit')
        seen = [self.last[n] for n in self.neighbours(c) if n in self.last]
        if not seen:
            return 0.0, 'unknown'
        if self.current in self.neighbours(c):
            return -branch, 'branch'
        return -branch * 0.8 * max(seen) / self.n, 'backtrack'


def cell_centre(cells: CellMap, c):
    """Map (x, y) of the middle of cell c, and the four map yaws along the cell axes
    (ahead, left, behind, right in the start frame)."""
    b = cells.bounds
    u = b.xmin + (c[0] + 0.5) * cells.cell
    v = b.ymin + (c[1] + 0.5) * cells.cell
    sx, sy, syaw = b.start
    co, si = math.cos(syaw), math.sin(syaw)
    return (sx + co * u - si * v, sy + si * u + co * v), \
        [syaw + k * math.pi / 2 for k in range(4)]


def dead_end_opening(walls):
    """walls: free distance from a cell's middle along its 4 axes, True where a wall is within
    the cell. A dead end (a scene room) has walls on 3 sides: the index of the open side,
    else None."""
    open_sides = [k for k, w in enumerate(walls) if not w]
    return open_sides[0] if len(open_sides) == 1 else None
