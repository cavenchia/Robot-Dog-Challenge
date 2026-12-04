"""The stairs found by their top tread, and open frames (handrails) told from curtains.

On by default (LITE3_STAIRS_TOP=false turns it off). Iyaad, 26 Nov, from the real-dog bag `full1`
(notes in the project doc stairs-detection-bag-findings.md):

- From the line-up spot (0.5-0.7 m) the LiDAR (pitched 15 deg down, ~0.41 m up) can't see the
  stairs' first step: the first edge it measures is the second riser (0.22-0.24 m). So the
  detector's first step reads too high and the stairs were typed unknown / terrain_triangles,
  then crossed in H-Step (35 deg tilt, aborted). The top tread (~0.35 m on the 26 Nov course)
  sits ~6 cm below the LiDAR and stays in view from anywhere with a line of sight.
- No terrain tile in the bag had a flat top that high (their tops read 0.10-0.23). The scene
  rooms' props did (shelves, cart trays ~0.38 m), so a flat top alone is not the stairs: it
  also needs lower treads beside it along its short side, or handrails above both long ends.
- The handrails were tracked as curtains (tracks 22, 24, 34, 39, 40, 56). Rays through the
  0.62-0.90 m band end behind a handrail (median 50-100 % of rays, open frame) but on the
  cloth (median 0-7 %, curtain tracks 28, 2, 47).

StairsTopMap accumulates a top-view grid over the run: per 5 cm cell, how many points fall in
the top-tread band, the lower-tread band, the handrail band, above a tread, and in total. A
cell is a tread when nearly all its points are in one tread band and none stand above it
(walls, rails, cloth, people and props all have points higher up). Connected top-tread cells
make a top; its short axis is the stairs' direction.

Pure numpy, unit tested in test/test_stairs_top.py.
"""

from collections import deque
from dataclasses import dataclass
import math

import numpy as np


@dataclass
class StairsTopParams:
    res: float = 0.05
    top_band: tuple = (0.27, 0.43)      # the top tread: 0.35 on the 26 Nov course
    low_band: tuple = (0.08, 0.26)      # the lower treads: 0.12 and 0.23 on the 26 Nov course
    above: float = 0.45                 # a point over this in a cell: not a tread
    rail_band: tuple = (0.62, 1.00)     # handrails 0.70-0.95; walls stop at ~0.55
    min_range: float = 0.45             # from the robot (points on the dog itself)
    max_range: float = 3.5
    min_cell_points: int = 3            # points in the band over the run
    purity: float = 0.85                # share of the cell's points in the band
    max_above_share: float = 0.02       # a stray point or two above (a person walking past)
    # (0.05 m^2 / 0.45 m: replaying full1 at 5 Hz one cloud at a time, the stairs top was firm
    # at 386 s, ~10 s after the dog first faced it, at 0.55 x 0.16 m; 0.10 / 0.60 waited to
    # 485 s, after the triangles crossing had started. No other top in the bag at either.)
    min_area: float = 0.05              # m^2 (the 26 Nov top, seen over a run: 0.95 x 0.54 m)
    min_length: float = 0.45            # across the stairs (between the rails)
    max_length: float = 1.30
    min_width: float = 0.12             # along the stairs
    low_reach: float = 0.45             # lower treads within this of the top's short side
    min_low_cells: int = 15             # 26 Nov stairs: 65, props: 1 and 3
    rail_strip: float = 0.20            # rails within this of a long end's line
    min_rail_cells: int = 4             # per long end
    size: float = 24.0                  # grid side (m), centred where the dog first was


@dataclass
class StairsTop:
    centre: np.ndarray                  # (2,) map frame
    axis: np.ndarray                    # (2,) unit, the stairs' direction (top's short axis)
    length: float                       # across the stairs (long axis)
    width: float                        # along the stairs (short axis)
    area: float
    low_cells: int                      # lower-tread cells beside the short sides
    rail_sides: int                     # long ends with handrail cells over them (0-2)
    firm: bool                          # a top with lower treads or rails on both sides

    @property
    def axis_yaw(self):
        return math.atan2(float(self.axis[1]), float(self.axis[0]))


class StairsTopMap:
    """Top-view tread grid accumulated over the run (map frame)."""

    def __init__(self, x0, y0, p: StairsTopParams = StairsTopParams()):
        self.p = p
        n = int(p.size / p.res) + 1
        self.x0, self.y0, self.n = float(x0), float(y0), n
        self.total = np.zeros((n, n), np.int32)
        self.top = np.zeros((n, n), np.int32)
        self.low = np.zeros((n, n), np.int32)
        self.high = np.zeros((n, n), np.int32)     # over p.above (any height)
        self.rail = np.zeros((n, n), np.int32)

    def _ij(self, xy):
        i = np.floor((xy[:, 0] - self.x0) / self.p.res).astype(np.int64)
        j = np.floor((xy[:, 1] - self.y0) / self.p.res).astype(np.int64)
        ok = (i >= 0) & (i < self.n) & (j >= 0) & (j < self.n)
        return i, j, ok

    def add(self, pts, floor_z, robot_xy):
        """pts (N, 3+) in the map frame; floor_z the floor the dog stands on (call this only
        when the dog stands level on the hall floor: a floor 10 cm off makes false tops)."""
        p = self.p
        if pts is None or len(pts) == 0 or not np.isfinite(floor_z):
            return
        d = np.hypot(pts[:, 0] - robot_xy[0], pts[:, 1] - robot_xy[1])
        near = (d > p.min_range) & (d < p.max_range)
        q = pts[near]
        h = q[:, 2] - floor_z
        keep = (h > -0.10) & (h < 1.6)
        q, h = q[keep], h[keep]
        i, j, ok = self._ij(q)
        i, j, h = i[ok], j[ok], h[ok]
        np.add.at(self.total, (i, j), 1)
        for grid, m in ((self.top, (h >= p.top_band[0]) & (h <= p.top_band[1])),
                        (self.low, (h >= p.low_band[0]) & (h <= p.low_band[1])),
                        (self.high, h > p.above),
                        (self.rail, (h >= p.rail_band[0]) & (h <= p.rail_band[1]))):
            np.add.at(grid, (i[m], j[m]), 1)

    def _tread(self, band):
        p = self.p
        tot = np.maximum(self.total, 1)
        return (band >= p.min_cell_points) & (band >= p.purity * tot) & \
            (self.high <= p.max_above_share * tot)

    def tops(self):
        """Every top-tread blob big enough to be the stairs' top, firm or not."""
        p = self.p
        top_cells = np.argwhere(self._tread(self.top))
        if len(top_cells) == 0:
            return []
        low_cells = np.argwhere(self._tread(self.low))
        low_xy = self._centres(low_cells)
        rail_xy = self._centres(np.argwhere(self.rail >= 3))
        out = []
        for comp in _components({(int(a), int(b)) for a, b in top_cells}):
            if len(comp) * p.res ** 2 < p.min_area:
                continue
            xy = self._centres(np.array(comp))
            c = xy.mean(axis=0)
            w, v = np.linalg.eigh(np.cov((xy - c).T))
            along_long = v[:, 1]
            axis = v[:, 0]
            s, t = (xy - c) @ along_long, (xy - c) @ axis
            length = float(np.ptp(s)) + p.res
            width = float(np.ptp(t)) + p.res
            if not (p.min_length <= length <= p.max_length) or width < p.min_width:
                continue
            c = c + along_long * 0.5 * (s.max() + s.min()) + axis * 0.5 * (t.max() + t.min())
            nlow = 0
            if len(low_xy):
                rel = low_xy - c
                a, b = rel @ axis, rel @ along_long
                nlow = int(np.count_nonzero((np.abs(a) > width / 2 - p.res) &
                                            (np.abs(a) < width / 2 + p.low_reach) &
                                            (np.abs(b) < length / 2)))
            sides = 0
            if len(rail_xy):
                rel = rail_xy - c
                a, b = rel @ axis, rel @ along_long
                for sign in (-1.0, 1.0):
                    m = (np.abs(b - sign * length / 2) < p.rail_strip) & \
                        (np.abs(a) < width / 2 + p.low_reach)
                    sides += int(np.count_nonzero(m) >= p.min_rail_cells)
            out.append(StairsTop(centre=c, axis=axis, length=length, width=width,
                                 area=len(comp) * p.res ** 2, low_cells=nlow, rail_sides=sides,
                                 firm=nlow >= p.min_low_cells or sides == 2))
        return out

    def _centres(self, ij):
        if len(ij) == 0:
            return np.zeros((0, 2))
        ij = np.asarray(ij, float)
        return np.stack([self.x0 + (ij[:, 0] + 0.5) * self.p.res,
                         self.y0 + (ij[:, 1] + 0.5) * self.p.res], axis=1)


def _components(cells):
    """8-connected components of a set of (i, j) cells."""
    left = set(cells)
    out = []
    while left:
        seed = left.pop()
        comp, todo = [seed], deque([seed])
        while todo:
            i, j = todo.popleft()
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    n = (i + di, j + dj)
                    if n in left:
                        left.remove(n)
                        comp.append(n)
                        todo.append(n)
        out.append(comp)
    return out


def open_fraction(pts, sensor, centre, along, length, floor_z, band=(0.62, 0.90),
                  hit_tol=0.08, behind=0.15, end_margin=0.05):
    """(hits, passes) for a vertical sheet standing on the line centre +- along * length / 2.

    Of the rays from sensor (x, y, z) to each point that cross the sheet's plane inside the
    sheet and within band above floor_z: hits end on the plane (within hit_tol), passes end more
    than `behind` past it. Cloth stops the rays; a handrail frame lets most through."""
    if pts is None or len(pts) == 0 or not np.isfinite(floor_z):
        return 0, 0
    s = np.asarray(sensor, float)
    u = np.array([along[0], along[1], 0.0], float)
    u /= max(np.linalg.norm(u), 1e-9)
    nrm = np.array([-u[1], u[0], 0.0])
    c = np.array([centre[0], centre[1], floor_z], float)
    V = pts[:, :3] - s
    den = V @ nrm
    num = float((c - s) @ nrm)
    ok = np.abs(den) > 1e-6
    k = np.zeros(len(V))
    k[ok] = num / den[ok]
    ok &= k > 0
    q = s + V * k[:, None]
    hq = q[:, 2] - floor_z
    sel = ok & (np.abs((q - c) @ u) < length / 2 - end_margin) & (hq >= band[0]) & (hq <= band[1])
    rng = np.linalg.norm(V, axis=1)
    rq = rng * k
    hits = sel & (np.abs(rng - rq) < hit_tol)
    passes = sel & (rng > rq + behind)
    return int(np.count_nonzero(hits)), int(np.count_nonzero(passes))


class OpenFrames:
    """Per-place median of open_fraction over the clouds: a handrail or other open frame where
    the median share of rays passing is open_min or more (5+ clouds of 30+ rays)."""

    def __init__(self, match=0.4, min_rays=30, min_clouds=5, open_min=0.45, keep=30):
        self.match, self.min_rays, self.min_clouds = match, min_rays, min_clouds
        self.open_min, self.keep = open_min, keep
        self.places = []                # [x, y, [shares]]

    def add(self, xy, hits, passes):
        if hits + passes < self.min_rays:
            return
        share = passes / float(hits + passes)
        for pl in self.places:
            if math.hypot(xy[0] - pl[0], xy[1] - pl[1]) < self.match:
                pl[2] = (pl[2] + [share])[-self.keep:]
                return
        self.places.append([float(xy[0]), float(xy[1]), [share]])

    def is_open(self, xy):
        for x, y, shares in self.places:
            if math.hypot(xy[0] - x, xy[1] - y) < self.match and \
                    len(shares) >= self.min_clouds and float(np.median(shares)) >= self.open_min:
                return True
        return False

    def open_places(self):
        return [(x, y) for x, y, sh in self.places
                if len(sh) >= self.min_clouds and float(np.median(sh)) >= self.open_min]
