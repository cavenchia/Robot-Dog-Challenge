"""Find rooms beside the dog's path from LiDAR points alone (pure numpy, no ROS).

caven, 2026-11-21: the course is a grid of ~1 m cells with rooms along a main corridor; the LiDAR
sees the cells as clean squares, and a room as a pocket that is "very irregular because it sees
the objects in the room". Room floors are not necessarily lower than the platform, so floor height
is not used.

So: walls show up as thin lines (one or two 0.1 m cells thick) in a top view of everything that
stands up from the floor; a room's furniture and props fill an area. Erode the occupied cells by a
square of `core` metres (walls vanish, filled areas keep a core), grow the cores back, and keep the
compact blobs near the path:

  occupied   a 0.1 m cell with >= `min_points` points between `min_height` (0.35 m: above the
             ~10-20 cm terrain cells) and `max_height` (1.7 m: not the ceiling or people's heads)
             above the floor; the 45-55 cm walls are in
  core       0.5 m: thinner than this is a wall
  compact    longest side <= `max_side` and side ratio <= `max_aspect` (a 7.7 m strip along the
             outer wall is not a room)
  near       within `max_path_dist` of where the dog has been (furniture in the lab outside the
             maze, seen over the 45-55 cm walls, is further away)
  low        at most `max_tall_frac` of its points above `tall_height` (1.0 m): the room's
             props sit below about the wall height; lab furniture, people and the corners of
             tall things seen over the walls stand higher

Checked on the real maze bag maze_1132 (2026-11-21, LiDAR only, walked from the start cell; the
dog fell at 96 s). caven: ONE room in it, at about (0, 1). Found at (-0.31, 1.16) after 60 s and
(-0.23, 1.03) at 95 s, 0.00 of its points above 1 m. Without the `low` test it also found a
1.9 x 1.4 m blob behind-left of the start at (-0.3, -1.1) from 30 s on (0.23-0.35 of its points
above 1 m, median height 1.04 m: not course props) and a 0.5 x 0.7 m one at (1.6, -0.4) at 75 s
(0.34). One bag, one room: thresholds are a first guess. A room prop taller than 1 m (a standing
mannequin) would fail the `low` test. The live detector labelled this room "stairs" +
"terrain_triangles" (and the tall stuff behind-left "curtain"), so a room found here should win
over those labels.

More real bags (caven confirmed each): room1 (20 Nov, first 100 s) one room at (1.56, 1.50);
stc_1319 one room at (0.0, 2.8); all three real rooms have 0.00 of their points above 1 m.
stc2_1345 had a false room in the lab outside the maze with 0.09 above 1 m, so `max_tall_frac`
is 0.05 (was 0.1). That bag's real room, at (1.1, 2.5), was never walked past and is not found.
"""

import dataclasses
import math

import numpy as np


@dataclasses.dataclass
class RoomParams:
    res: float = 0.1
    min_height: float = 0.35
    max_height: float = 1.7
    min_points: int = 20
    core: float = 0.5
    min_area: float = 0.35
    max_side: float = 3.0
    max_aspect: float = 3.0
    max_path_dist: float = 2.0
    tall_height: float = 1.0
    max_tall_frac: float = 0.05


@dataclasses.dataclass
class Room:
    x: float
    y: float
    size_x: float
    size_y: float
    area: float
    path_dist: float
    tall_frac: float = 0.0


def _box_count(mask, r):
    """Number of True cells in the (2r+1)^2 square around each cell (zero padded)."""
    m = np.pad(mask.astype(np.int32), r)
    c = np.cumsum(np.cumsum(m, 0), 1)
    c = np.pad(c, ((1, 0), (1, 0)))
    k = 2 * r + 1
    return c[k:, k:] - c[:-k, k:] - c[k:, :-k] + c[:-k, :-k]


def _erode(mask, r):
    return _box_count(mask, r) == (2 * r + 1) ** 2


def _dilate(mask, r):
    return _box_count(mask, r) > 0


def _label(mask):
    """4-connected components: list of (rows, cols) index arrays."""
    seen = np.zeros_like(mask, dtype=bool)
    out = []
    nx, ny = mask.shape
    for i0, j0 in zip(*np.nonzero(mask)):
        if seen[i0, j0]:
            continue
        stack, cells = [(i0, j0)], []
        seen[i0, j0] = True
        while stack:
            i, j = stack.pop()
            cells.append((i, j))
            for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
                if 0 <= a < nx and 0 <= b < ny and mask[a, b] and not seen[a, b]:
                    seen[a, b] = True
                    stack.append((a, b))
        c = np.array(cells)
        out.append((c[:, 0], c[:, 1]))
    return out


def occupancy(points, floor_z, p=RoomParams(), bounds=None):
    """Counts of points standing up from the floor per cell. points: N x 3 in a level frame.
    Returns (counts, tall, x0, y0); tall counts only the points above tall_height."""
    h = points[:, 2] - floor_z
    keep = (h > p.min_height) & (h <= p.max_height)
    pts, high = points[keep], h[keep] > p.tall_height
    if bounds is None:
        if len(pts) == 0:
            return np.zeros((1, 1), int), np.zeros((1, 1), int), 0.0, 0.0
        x0, y0 = pts[:, 0].min() - p.core, pts[:, 1].min() - p.core
        x1, y1 = pts[:, 0].max() + p.core, pts[:, 1].max() + p.core
    else:
        x0, y0, x1, y1 = bounds
    nx, ny = int(math.ceil((x1 - x0) / p.res)) + 1, int(math.ceil((y1 - y0) / p.res)) + 1
    ix = ((pts[:, 0] - x0) / p.res).astype(int)
    iy = ((pts[:, 1] - y0) / p.res).astype(int)
    ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    counts = np.zeros((nx, ny), int)
    np.add.at(counts, (ix[ok], iy[ok]), 1)
    tall = np.zeros((nx, ny), int)
    np.add.at(tall, (ix[ok & high], iy[ok & high]), 1)
    return counts, tall, x0, y0


def find_rooms(counts, tall, x0, y0, path_xy, p=RoomParams()):
    """Rooms from the occupancy grids (see occupancy) and the dog's path (M x 2)."""
    occ = counts >= p.min_points
    r = max(1, int(round(p.core / p.res / 2)))
    blobs = _dilate(_erode(occ, r), r) & occ
    path_xy = np.asarray(path_xy, float).reshape(-1, 2)
    rooms = []
    for ii, jj in _label(blobs):
        area = len(ii) * p.res * p.res
        sx, sy = (np.ptp(ii) + 1) * p.res, (np.ptp(jj) + 1) * p.res
        if area < p.min_area or max(sx, sy) > p.max_side or max(sx, sy) / min(sx, sy) > p.max_aspect:
            continue
        tall_frac = float(tall[ii, jj].sum() / max(1, counts[ii, jj].sum()))
        if tall_frac > p.max_tall_frac:
            continue
        cx, cy = x0 + (ii.mean() + 0.5) * p.res, y0 + (jj.mean() + 0.5) * p.res
        dist = float(np.min(np.hypot(path_xy[:, 0] - cx, path_xy[:, 1] - cy))) if len(path_xy) \
            else float('inf')
        if dist > p.max_path_dist:
            continue
        rooms.append(Room(float(cx), float(cy), float(sx), float(sy), float(area), dist,
                          tall_frac))
    return rooms
