"""Pure-numpy geometry for finding climbable obstacles in a point cloud.

Nothing here imports ROS, so it can be unit-tested anywhere. All functions work
in one "world" frame whose z axis points up (map or odom), with the sensor at
``sensor_xy``.

Pipeline (see ``detect_obstacles``):
  1. estimate the floor height,
  2. keep points that stand above the floor ("raised" points) and rasterise them,
  3. sort the raster cells into three kinds:
       low      everything in the cell is below tall_height: treads, ramps, slats, a pipe
       tall     reaches the floor and rises above tall_height: walls, posts, box side walls
       hanging  nothing below hang_min_height, and floor seen behind it through the gap under
                it (on the sensor's line of sight, within hang_floor_behind): a curtain. A wall
                top whose lower part is hidden shows no floor behind it
     In a walled arena every obstacle touches a wall; splitting by kind keeps the low part of
     an obstacle apart from the walls next to it, and a curtain apart from the posts it hangs on,
  4. split low cells into connected clusters, fit a minimum-area rectangle to each,
  5. for every rectangle side that faces the sensor, build the edge height
     profile along that side and look for an entry segment wide enough for the
     dog whose edge is low enough to step onto,
  6. return one candidate per cluster (the best entry), plus one per thin hanging panel
     between two tall ends (a curtain in a doorway; entry_step_height 0, clearance = its
     bottom edge). Tall clusters only go to `rejected` (walls, an obstacle seen side-on).
"""

from dataclasses import dataclass, field, replace
import math
import os

import numpy as np


@dataclass
class DetectorParams:
    cell: float = 0.04                 # raster cell size (m)
    min_raise: float = 0.04            # a point this far above the floor counts as obstacle
    max_consider_height: float = 1.5   # ignore points above this (ceilings, people's heads)
    min_cluster_cells: int = 15        # drop clusters smaller than this
    min_cluster_extent: float = 0.25   # drop clusters whose longer side is smaller (m)
    # a low cluster this many cells long is several side-by-side obstacles touching (the stairs
    # and the tile beside them read as one 1.6-2.05 m face in 7 of 9 3x5_real runs): cut into
    # round(length / split_cell) equal parts along its long side. Opt-in until a sim A/B
    # (LITE3_SPLIT_CLUSTERS=true; the old booklet cells are 1.6-1.9 m wide), 0 = off
    split_cell: float = 1.02 if os.environ.get('LITE3_SPLIT_CLUSTERS', '').lower() in \
        ('1', 'true', 'on') else 0.0
    split_min_length: float = 1.45
    # opt-in (LITE3_LOW_JOIN_M, e.g. 0.20): low cells up to this far apart join one cluster, so
    # the troughs' 10 cm ribs with bare floor between them read as one tile, not thin strips
    # (F tr599 t1: trial 1's troughs only ever came out as a 0.17 m deep strip at its far end,
    # entry y 1.88 not 1.07, and Nav2 legs ran over the near ribs). 0 = off
    low_join: float = 0.0
    face_band: float = 0.12            # depth of the strip behind an edge used for its height (m)
    flush_band: float = 0.35           # ... for edge bins with nothing raised in face_band (m)
    profile_bin: float = 0.04          # bin size along the edge (m)
    min_bin_points: int = 3            # bins with fewer points are "unknown"
    edge_percentile: float = 90.0      # percentile of heights in a bin used as the edge height
    min_entry_width: float = 0.50      # dog is 0.37 m wide; this includes margin (m)
    # 0.24, was 0.16 (caven 2026-11-22, real test mazes): most tiles stand on ~20 cm boxes,
    # stepped up onto from the floor
    max_entry_step: float = 0.24       # highest edge the dog can step onto (m)
    # ... except an uneven edge (a block field's front row: the tallest of 3-4 blocks across
    # the entry), tried only when no entry under max_entry_step exists. OFF (= max_entry_step)
    # until tried on the real block field: 0.22 lets most block fields in, but in Gazebo it also
    # made the ramp-and-ledge box, seen from some angles, a 20 cm "block field".
    max_rough_entry_step: float = 0.24
    rough_entry_min: float = 0.025     # edge_roughness (p90 - p10 across the entry) that counts as uneven
    min_face_support: float = 0.5      # fraction of a side's bins that must have data
    floor_bin: float = 0.02
    floor_min_fraction: float = 0.03   # lowest z bin with at least this share of points is the floor
    fixed_floor_z: float = float('nan')  # set to use a known floor height instead
    # The floor is taken where the dog is about to put its feet: the nearest floor_near_band of
    # points ahead of it (within floor_near_max, |v| < floor_near_halfwidth). The course stands
    # on a base ~10 cm above the lab floor; from the base the lowest floor in view can be the
    # lab floor past the edge, which would make the whole base look like a 10 cm obstacle.
    floor_near_max: float = 2.0
    floor_near_halfwidth: float = 0.5
    floor_near_band: float = 0.30
    floor_near_min_points: int = 40
    floor_near_fraction: float = 0.25
    tall_height: float = 0.40          # a cell reaching higher than this is a wall/post (m)
    # low points seen through a gap in a wall (board joints and slots) are left out
    # (LITE3_SEEN_THROUGH=false keeps them)
    drop_seen_through: bool = os.environ.get('LITE3_SEEN_THROUGH', 'true').lower() not in \
        ('0', 'false', 'off')
    # opt-in (LITE3_FACE_ON_ENTRY=true): when a side faces the sensor nearly square on
    # (facing >= 0.8), sides seen at a slant (facing < 0.5) are not entries. Real box_one bags
    # 25 Nov: 3/13 single tracks came out side-on (yaw +-82-88) and 8/13 split with a side-face
    # half, the front edge being inside the LiDAR's ~1.3 m floor blind zone
    prefer_face_on: bool = os.environ.get('LITE3_FACE_ON_ENTRY', '').lower() in \
        ('1', 'true', 'on', 'yes')
    hang_min_height: float = 0.16      # a cell with nothing below this is hanging (m); 0.25 until the sim cloth was lowered to 20 cm (caven, 2026-11-12); 0.12 took 13-15 cm box and stairs steps for curtains
    hang_floor_behind: float = 1.5     # ... if floor is seen this close behind it (m)
    hang_occluder_dist: float = 1.2    # ... and nothing raised this close in front of it (m)
    attach_margin: float = 0.08        # tall cells this close count towards max_height (m)
    curtain_min_width: float = 0.40    # a hanging panel must be at least this wide (m); the
    # LiDAR sees the floor under only part of a 0.92 m cloth in one scan (0.44 m, 3x6 seed 101)
    curtain_max_thickness: float = 0.20
    # the cloth must hang at least this far (top to bottom): a handrail or a bar between two
    # posts (the stairs' rails, seen from the side) is thin and must never be pushed into
    curtain_min_panel_height: float = 0.12
    curtain_view_top_margin: float = 0.03   # ... unless the panel reaches the top of the view
    curtain_end_gap: float = 0.15      # tall cells (posts, walls) within this of both ends


@dataclass
class Rect:
    center: np.ndarray        # (2,)
    axes: np.ndarray          # (2, 2) rows are unit axes u, v
    half: np.ndarray          # (2,) half extents along u, v

    def corners(self):
        u, v = self.axes
        hu, hv = self.half
        c = self.center
        return np.array([c + hu * u + hv * v, c - hu * u + hv * v,
                         c - hu * u - hv * v, c + hu * u - hv * v])

    def sides(self):
        """Yield (edge_midpoint, edge_direction, outward_normal, edge_length, depth)."""
        u, v = self.axes
        hu, hv = self.half
        c = self.center
        for sign in (1.0, -1.0):
            yield c + sign * hu * u, v, sign * u, 2 * hv, 2 * hu
            yield c + sign * hv * v, u, sign * v, 2 * hu, 2 * hv


@dataclass
class Candidate:
    entry_xy: np.ndarray          # centre of the entry on the face, floor level
    direction: np.ndarray         # unit vector into the obstacle
    entry_width: float
    entry_step_height: float
    face_width: float
    depth: float
    max_height: float
    footprint: Rect
    num_points: int
    profile: list = field(default_factory=list)   # edge heights along the face (nan = unknown)
    clearance: float = 0.0        # free height under it (0 for anything standing on the floor)
    inner_height: float = 0.0     # 98th percentile height of the low part (no walls or posts)
    edge_roughness: float = 0.0   # spread (p90 - p10) of the edge heights across the entry
    edge_steps: int = 0           # height changes along the low part of the face (blocks: many)
    # share of the footprint rectangle's raster cells with raised points: ~1 for a solid
    # plateau (the course base, a flat cell seen from the lab floor), low for slats or troughs
    # (the gaps show the floor below, which is not raised)
    fill: float = 0.0
    top_spread: float = 0.0       # p90 - p10 of the heights inside (a level plateau: ~0)
    # share of the raster cells inside the footprint that show the floor (h < min_raise):
    # the gaps of slats and troughs. ~0 for a plateau (the course base seen from the lab floor)
    holes: float = 0.0

    @property
    def yaw(self):
        return math.atan2(self.direction[1], self.direction[0])


def estimate_floor_z(z, p: DetectorParams):
    if not math.isnan(p.fixed_floor_z):
        return p.fixed_floor_z
    if z.size == 0:
        return float('nan')
    lo, hi = np.percentile(z, 0.5), np.percentile(z, 99.5)
    if hi - lo < p.floor_bin:
        return float(np.median(z))
    bins = np.arange(lo, hi + p.floor_bin, p.floor_bin)
    counts, edges = np.histogram(z, bins=bins)
    need = max(5, int(p.floor_min_fraction * z.size))
    for i, c in enumerate(counts):
        if c >= need:
            sel = (z >= edges[i]) & (z < edges[i + 1] + p.floor_bin)
            return float(np.median(z[sel]))
    return float(lo)


def estimate_floor_near(u, v, z, p: DetectorParams):
    """Floor height just ahead of the dog's feet. u, v: point offsets in the robot frame
    (u forward), z: heights. NaN when too few points are in front of the dog."""
    near = (u > 0.0) & (u < p.floor_near_max) & (np.abs(v) < p.floor_near_halfwidth)
    if np.count_nonzero(near) < p.floor_near_min_points:
        return float('nan')
    un, zn = u[near], z[near]
    band = un < np.min(un) + p.floor_near_band
    if np.count_nonzero(band) < p.floor_near_min_points:
        # sparse first returns: take the nearest floor_near_min_points instead
        band = np.argsort(un)[:p.floor_near_min_points]
    return estimate_floor_z(zn[band], replace(p, floor_min_fraction=p.floor_near_fraction))


def cluster_cells(ij, reach=1):
    """8-connected components of integer cells (cells up to `reach` apart join). Returns list
    of index arrays into ij."""
    if len(ij) == 0:
        return []
    lookup = {}
    for idx, (i, j) in enumerate(map(tuple, ij)):
        lookup.setdefault((i, j), []).append(idx)
    seen = set()
    clusters = []
    for start in lookup:
        if start in seen:
            continue
        stack = [start]
        seen.add(start)
        members = []
        while stack:
            ci, cj = stack.pop()
            members.extend(lookup[(ci, cj)])
            for di in range(-reach, reach + 1):
                for dj in range(-reach, reach + 1):
                    nb = (ci + di, cj + dj)
                    if nb in lookup and nb not in seen:
                        seen.add(nb)
                        stack.append(nb)
        clusters.append(np.array(members))
    return clusters


def convex_hull(pts):
    """Andrew's monotone chain. pts (N,2) -> hull (M,2) counter-clockwise."""
    pts = np.unique(np.round(pts, 6), axis=0)
    if len(pts) <= 2:
        return pts
    pts = pts[np.lexsort((pts[:, 1], pts[:, 0]))]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in pts[::-1]:
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1])


SPLITS = [0]   # extra parts made by _split_long so far (the detector logs it)


def _split_long(xy, idx, p):
    """[idx] or idx cut into equal parts along the long side of its min-area rectangle."""
    if len(idx) < 2 * p.min_cluster_cells:
        return [idx]
    rect = min_area_rect(xy)
    a = int(np.argmax(rect.half))
    length = 2 * rect.half[a]
    if length < p.split_min_length:
        return [idx]
    n = max(2, int(round(length / p.split_cell)))
    t = (xy - rect.center) @ rect.axes[a] + rect.half[a]
    part = np.minimum((t / (length / n)).astype(int), n - 1)
    return [idx[part == q] for q in range(n) if np.any(part == q)]


def min_area_rect(pts):
    hull = convex_hull(pts)
    if len(hull) < 3:
        c = pts.mean(axis=0)
        return Rect(c, np.eye(2), np.array([0.01, 0.01]))
    best = None
    for k in range(len(hull)):
        e = hull[(k + 1) % len(hull)] - hull[k]
        n = np.linalg.norm(e)
        if n < 1e-9:
            continue
        u = e / n
        v = np.array([-u[1], u[0]])
        pu, pv = hull @ u, hull @ v
        area = (pu.max() - pu.min()) * (pv.max() - pv.min())
        if best is None or area < best[0]:
            best = (area, u, v, pu, pv)
    _, u, v, pu, pv = best
    cu, cv = (pu.max() + pu.min()) / 2, (pv.max() + pv.min()) / 2
    center = cu * u + cv * v
    return Rect(center, np.vstack([u, v]), np.array([(pu.max() - pu.min()) / 2,
                                                     (pv.max() - pv.min()) / 2]))


def edge_profile(xy, h, mid, along, inward, length, p: DetectorParams):
    """Edge heights along one rectangle side.

    Points within ``face_band`` behind the edge are binned along the edge; each
    bin's height is a high percentile of its points (nan if too few points).
    Returns (bin_centres_along, heights).
    """
    rel = xy - mid
    s = rel @ along
    d = rel @ inward
    sel = (d >= -p.cell) & (d <= p.face_band) & (np.abs(s) <= length / 2 + p.cell)
    nbins = max(1, int(math.ceil(length / p.profile_bin)))
    centres = (np.arange(nbins) + 0.5) * (length / nbins) - length / 2
    heights = np.full(nbins, np.nan)
    if not np.any(sel):
        return centres, heights
    idx = np.clip(((s[sel] + length / 2) / (length / nbins)).astype(int), 0, nbins - 1)
    hs = h[sel]
    for b in range(nbins):
        vals = hs[idx == b]
        if vals.size >= p.min_bin_points:
            heights[b] = np.percentile(vals, p.edge_percentile)
    return centres, heights


def count_edge_steps(heights, cap, min_jump=0.015):
    """Height changes of at least min_jump along the edge profile, over the bins no higher than
    cap (walls and posts left out). A jump spread over neighbouring bins (an edge that falls
    inside a bin) counts once. A block field's front row changes height every block; a box
    with a ramp half and a ledge half changes once."""
    h = np.asarray([x for x in heights if not np.isnan(x) and x <= cap])
    if h.size < 2:
        return 0
    jump = np.abs(np.diff(h)) >= min_jump
    return int(np.count_nonzero(jump[1:] & ~jump[:-1]) + (1 if jump[0] else 0))


def find_entry(centres, heights, p: DetectorParams, cap=None):
    """Best contiguous run of known, low-enough bins at least min_entry_width wide.

    Picks the run with the lowest maximum edge height, then the widest, and
    returns (centre_along, width, step_height) for a window of exactly the
    needed width placed in the middle of that run, or None.
    """
    if len(centres) < 2:
        return None
    binw = centres[1] - centres[0]
    need = max(1, int(math.ceil(p.min_entry_width / binw)))
    ok = ~np.isnan(heights) & (heights <= (p.max_entry_step if cap is None else cap))
    best = None
    i = 0
    n = len(heights)
    while i < n:
        if not ok[i]:
            i += 1
            continue
        j = i
        while j < n and ok[j]:
            j += 1
        if j - i >= need:
            # slide a window of `need` bins inside the run, keep the lowest one
            for a in range(i, j - need + 1):
                hmax = float(np.max(heights[a:a + need]))
                mid_dist = abs((a + need / 2) - (i + j) / 2)
                key = (round(hmax, 2), mid_dist)
                if best is None or key < best[0]:
                    best = (key, a, hmax)
        i = j
    if best is None:
        return None
    _, a, hmax = best
    centre = float(np.mean(centres[a:a + need]))
    return centre, need * binw, hmax


def _cell_stats(ij, h):
    """Per raster cell: (unique cells (K,2), inverse index (N,), min h (K,), max h (K,))."""
    cells, inv = np.unique(ij, axis=0, return_inverse=True)
    inv = inv.ravel()
    k = len(cells)
    hmin = np.full(k, np.inf)
    hmax = np.full(k, -np.inf)
    np.minimum.at(hmin, inv, h)
    np.maximum.at(hmax, inv, h)
    return cells, inv, hmin, hmax


def _floor_behind(cells, floor_cells, sensor_xy, p):
    """For each cell, is floor seen beyond it on the line from the sensor (within
    hang_floor_behind, one cell either side)? The camera sees under a curtain (the floor
    behind it); a wall hides the floor behind it."""
    ref = set(map(tuple, floor_cells))
    out = np.zeros(len(cells), dtype=bool)
    if not ref:
        return out
    centres = (cells + 0.5) * p.cell
    d = centres - np.asarray(sensor_xy, dtype=float)[:2]
    n = np.linalg.norm(d, axis=1, keepdims=True)
    u = d / np.maximum(n, 1e-6)
    steps = np.arange(p.cell, p.hang_floor_behind + 1e-9, p.cell)
    for k in range(len(cells)):
        pts = centres[k] + steps[:, None] * u[k]
        ij = np.floor(pts / p.cell).astype(int)
        for i, j in ij:
            if any((i + di, j + dj) in ref for di in (-1, 0, 1) for dj in (-1, 0, 1)):
                out[k] = True
                break
    return out


def _hidden_below(cells, raised_cells, sensor_xy, p):
    """For each cell, is there something raised on the line back to the sensor, within
    hang_occluder_dist? Then the gap under it may only be hidden, not open: a wall seen over a
    terrain cell's 45 cm side board looked like a panel hanging at 36 cm (Gazebo, tight grid
    round 5). A curtain hangs in a doorway with clear floor in front."""
    ref = set(map(tuple, raised_cells))
    out = np.zeros(len(cells), dtype=bool)
    if not ref or p.hang_occluder_dist <= 0:
        return out
    centres = (cells + 0.5) * p.cell
    d = np.asarray(sensor_xy, dtype=float)[:2] - centres
    n = np.linalg.norm(d, axis=1, keepdims=True)
    u = d / np.maximum(n, 1e-6)
    for k in range(len(cells)):
        reach = min(p.hang_occluder_dist, float(n[k, 0]) - 0.3)
        steps = np.arange(3 * p.cell, reach + 1e-9, p.cell)
        if not len(steps):
            continue
        ij = np.floor((centres[k] + steps[:, None] * u[k]) / p.cell).astype(int)
        if any((i, j) in ref for i, j in ij):
            out[k] = True
    return out


def _near(cells, ref_cells, r):
    """For each cell, is there a ref cell within r cells (Chebyshev)?"""
    ref = set(map(tuple, ref_cells))
    out = np.zeros(len(cells), dtype=bool)
    if not ref:
        return out
    for n, (i, j) in enumerate(map(tuple, cells)):
        for di in range(-r, r + 1):
            for dj in range(-r, r + 1):
                if (i + di, j + dj) in ref:
                    out[n] = True
                    break
            if out[n]:
                break
    return out


INNER_SIDE_BAND = 0.15


def _step_candidate(cxy, ch, rect, sensor_xy, p):
    """Best entry on a low cluster (see module doc), or None."""
    best = None
    min_facing = 0.2
    if p.prefer_face_on:
        facings = [((sensor_xy - mid) @ outward) / max(np.linalg.norm(sensor_xy - mid), 1e-6)
                   for mid, _, outward, _, _ in rect.sides()]
        if max(facings) >= 0.8:
            min_facing = 0.5
    for mid, along, outward, length, depth in rect.sides():
        to_sensor = sensor_xy - mid
        dist = np.linalg.norm(to_sensor)
        if dist < 1e-6 or (to_sensor @ outward) / dist < min_facing:
            continue   # side not facing the sensor: we can't see its edge
        centres, heights = edge_profile(cxy, ch, mid, along, -outward, length, p)
        if np.any(np.isnan(heights)):
            # a cell flush with the floor the dog stands on (the challenge course's 10 cm
            # platforms, 2026-11-10): a ramp or a rim rises past min_raise only some way in, so
            # its edge bins are empty. Take the lowest raised points a bit deeper instead.
            _, deep = edge_profile(cxy, ch, mid, along, -outward, length,
                                   replace(p, face_band=p.flush_band, edge_percentile=10.0))
            heights = np.where(np.isnan(heights), deep, heights)
        support = np.mean(~np.isnan(heights))
        if support < p.min_face_support:
            continue
        entry = find_entry(centres, heights, p)
        if entry is None and p.max_rough_entry_step > p.max_entry_step:
            # no entry the dog can step onto: an uneven edge (block field) may still have one
            entry = find_entry(centres, heights, p, p.max_rough_entry_step)
        if entry is None:
            continue
        s, width, step = entry
        win = np.abs(centres - s) <= width / 2
        known = heights[win & ~np.isnan(heights)]
        rough = float(np.percentile(known, 90) - np.percentile(known, 10)) if known.size else 0.0
        if step > p.max_entry_step and rough < p.rough_entry_min:
            continue
        facing = (to_sensor @ outward) / dist
        score = (step, -facing)
        # inside height: leave out a band along both sides (a terrain cell's 40 cm side boards,
        # whose faces fill a good share of a camera's points)
        lat = np.abs((cxy - mid) @ along)
        mid_part = ch[lat < length / 2 - INNER_SIDE_BAND]
        inner_pts = mid_part if mid_part.size >= 10 else ch
        inner = float(np.percentile(inner_pts, 98))
        spread = float(np.percentile(inner_pts, 90) - np.percentile(inner_pts, 10))
        n_cells = len(np.unique(np.floor(cxy / p.cell).astype(int), axis=0))
        fill = min(1.0, n_cells * p.cell * p.cell / max(4 * rect.half[0] * rect.half[1], 1e-6))
        if best is None or score < best[0]:
            best = (score, Candidate(
                entry_xy=mid + s * along,
                direction=-outward,
                entry_width=width,
                entry_step_height=step,
                face_width=length,
                depth=depth,
                max_height=float(np.percentile(ch, 98)),
                footprint=rect,
                num_points=len(ch),
                profile=[None if math.isnan(x) else round(float(x), 3) for x in heights],
                inner_height=inner,
                edge_roughness=rough,
                edge_steps=count_edge_steps(heights, p.max_rough_entry_step),
                fill=fill, top_spread=spread))
    return None if best is None else best[1]


def _curtain_candidate(cxy, ch, rect, sensor_xy, tall_xy, p, side_touch=0.0,
                       view_top=float('inf')):
    """A thin hanging panel with a post or wall at both ends, seen from the front, or None.

    side_touch is the share of its cells right next to a tall cell. A curtain only touches
    its posts, at the ends; a strip of wall top that looked "hanging" touches the wall all
    along (and would send the dog into the wall)."""
    if side_touch > 0.35:
        return None
    k = int(np.argmin(rect.half))
    thick, width = 2 * rect.half[k], 2 * rect.half[1 - k]
    if width < p.curtain_min_width or thick > p.curtain_max_thickness:
        return None
    # A thin band is a rail, unless the camera's view ends at its top (seen from close by,
    # only the bottom of the cloth is in view: Gazebo arenas, at 1-1.5 m). A rail between
    # posts has the posts showing above it.
    if np.percentile(ch, 95) - np.percentile(ch, 5) < p.curtain_min_panel_height and \
            float(np.max(ch)) < view_top - p.curtain_view_top_margin:
        return None
    n = rect.axes[k].copy()
    to_c = rect.center - sensor_xy
    dist = np.linalg.norm(to_c)
    if dist < 1e-6 or abs(to_c @ n) / dist < 0.3:
        return None          # seen edge-on: can't tell its face
    if to_c @ n < 0:
        n = -n               # crossing direction: away from the sensor
    along = rect.axes[1 - k]
    if len(tall_xy) == 0:
        return None
    for end in (1.0, -1.0):
        e = rect.center + end * (width / 2) * along
        if np.min(np.linalg.norm(tall_xy - e, axis=1)) > p.curtain_end_gap + p.cell:
            return None      # not hung between posts or walls
    bottom = float(np.percentile(ch, 5))
    return Candidate(
        entry_xy=rect.center - (thick / 2) * n,
        direction=n,
        entry_width=width,
        entry_step_height=0.0,
        face_width=width,
        depth=thick,
        max_height=float(np.percentile(ch, 98)),
        footprint=rect,
        num_points=len(ch),
        clearance=bottom,
        inner_height=0.0)


def _seen_through(cells, cmin, cmax, tall, sensor_xy, sensor_h, p, skip=0.15, near=2,
                  base=0.10):
    """For each cell: is it seen through a wall? The ray from the sensor to it passes a tall
    cell (a wall) between that wall's lowest and highest points, so through a gap in it: the
    joints and slots of the board walls, which the LiDAR sees through (the samplelayout bag).
    3x5_real E tr29 t1: the blocks tile behind the dead end's wall, seen through its slots,
    became two triangles tracks in the flat dead end; the dog went in for them and stuck there.
    A handrail (nothing low under it) or a wall the ray clears (over its top) does not count.
    cells (K,2); cmin, cmax (K,) heights over the floor; tall (K,) bool; sensor_h over the floor.
    Returns a bool (K,) array."""
    out = np.zeros(len(cells), dtype=bool)
    if not tall.any() or (~tall).sum() == 0:
        return out
    tc = cells[tall]
    i0, j0 = tc.min(axis=0)
    i1, j1 = tc.max(axis=0)
    lo = np.full((i1 - i0 + 1, j1 - j0 + 1), np.inf)
    hi = np.full((i1 - i0 + 1, j1 - j0 + 1), -np.inf)
    lo[tc[:, 0] - i0, tc[:, 1] - j0] = cmin[tall]
    hi[tc[:, 0] - i0, tc[:, 1] - j0] = cmax[tall]
    idx = np.nonzero(~tall)[0]
    centres = (cells[idx] + 0.5) * p.cell
    s = np.asarray(sensor_xy, dtype=float)[:2]
    d = centres - s
    n = np.linalg.norm(d, axis=1)
    u = d / np.maximum(n, 1e-6)[:, None]
    hz = (cmin[idx] + cmax[idx]) / 2
    steps = np.arange(skip, float(n.max()) + 1e-9, p.cell)
    if not len(steps):
        return out
    ok = steps[None, :] < (n - near * p.cell)[:, None]               # (M, S)
    xy = s[None, None, :] + steps[None, :, None] * u[:, None, :]     # (M, S, 2)
    ij = np.floor(xy / p.cell).astype(int)
    ii, jj = ij[..., 0] - i0, ij[..., 1] - j0
    inb = ok & (ii >= 0) & (ii <= i1 - i0) & (jj >= 0) & (jj <= j1 - j0)
    ii, jj = np.clip(ii, 0, i1 - i0), np.clip(jj, 0, j1 - j0)
    ray = sensor_h + (hz[:, None] - sensor_h) * (steps[None, :] / np.maximum(n, 1e-6)[:, None])
    # (a wall stands on the floor: its lowest point within base of it. A handrail, or the
    # stairs' side under one, starts higher and is never a wall here)
    lw = lo[ii, jj]
    through = inb & (lw < base) & (lw + 0.03 < ray) & (ray < hi[ii, jj] - 0.03)
    out[idx] = through.any(axis=1)
    return out


def detect_obstacles(points, sensor_xy, p: DetectorParams = DetectorParams(), rejected=None,
                     sensor_z=None):
    """points (N,3) in a z-up world frame. Returns (floor_z, [Candidate]).
    sensor_z: the sensor's height in the same frame; given, low points seen through a gap in a
    wall are left out (_seen_through).

    If `rejected` is a list, raised clusters with no usable entry on any side facing the sensor
    (for example the terrain box seen side-on, only its tall side wall visible) are appended to
    it as (Rect, max_height, num_points). The mission walks around those to look for an entry."""
    points = np.asarray(points, dtype=float)
    points = points[np.all(np.isfinite(points), axis=1)]
    if len(points) < 20:
        return float('nan'), []
    floor = estimate_floor_z(points[:, 2], p)
    h_all = points[:, 2] - floor
    keep = (h_all >= p.min_raise) & (h_all <= p.max_consider_height)
    pts = points[keep]
    h = h_all[keep]
    if len(pts) < p.min_cluster_cells:
        return floor, []
    ij = np.floor(pts[:, :2] / p.cell).astype(int)
    cells, inv, cmin, cmax = _cell_stats(ij, h)
    on_floor = np.abs(h_all) < p.min_raise
    floor_cells = np.unique(np.floor(points[on_floor, :2] / p.cell).astype(int), axis=0)
    hanging = cmin >= p.hang_min_height
    if hanging.any():
        # floor seen under it, behind it: not the top of a wall seen from below. Decided by
        # majority over the cells around it (8 cm): the LiDAR sees the floor behind a cloth
        # only between its scan lines, and the cells it missed (a third, 3x6 round 14) counted
        # as tall, joined the posts and the walls, and the curtain was never found.
        idx = np.nonzero(hanging)[0]
        fb = _floor_behind(cells[idx], floor_cells, sensor_xy, p).astype(float)
        votes = {tuple(c): f for c, f in zip(cells[idx], fb)}
        for n, (i, j) in enumerate(map(tuple, cells[idx])):
            near = [votes[(i + di, j + dj)] for di in range(-2, 3) for dj in range(-2, 3)
                    if (i + di, j + dj) in votes]
            hanging[idx[n]] = fb[n] > 0 or np.mean(near) >= 0.5
    if hanging.any():
        # and nothing raised in front that could hide its lower part
        hanging[hanging] = ~_hidden_below(cells[hanging], cells[~hanging], sensor_xy, p)
    tall = ~hanging & (cmax > p.tall_height)
    low = ~hanging & ~tall
    kind_c = np.where(hanging, 2, np.where(tall, 1, 0))
    if sensor_z is not None and p.drop_seen_through:
        thru = low & _seen_through(cells, cmin, cmax, tall, sensor_xy, sensor_z - floor, p)
        kind_c = np.where(thru, -1, kind_c)
    kind = kind_c[inv]     # per point
    sensor_xy = np.asarray(sensor_xy, dtype=float)
    tall_xy = pts[kind == 1, :2]
    tall_cells = cells[tall]
    cands = []
    for k in (0, 2, 1):
        sel = np.nonzero(kind == k)[0]
        reach_ = max(1, int(round(p.low_join / p.cell))) if k == 0 and p.low_join > 0 else 1
        groups = [sel[members] for members in cluster_cells(ij[sel], reach_)]
        if k == 0 and p.split_cell > 0:
            n0 = len(groups)
            groups = [g for grp in groups for g in _split_long(pts[grp, :2], grp, p)]
            SPLITS[0] += len(groups) - n0
        for idx in groups:
            if len(np.unique(ij[idx], axis=0)) < p.min_cluster_cells:
                continue
            cxy, ch = pts[idx, :2], h[idx]
            rect = min_area_rect(cxy)
            if 2 * rect.half.max() < p.min_cluster_extent:
                continue
            cand = None
            if k == 0:
                cand = _step_candidate(cxy, ch, rect, sensor_xy, p)
                if cand is not None:
                    # walls, posts and box side walls attached to it count for its height
                    rel = pts[:, :2] - rect.center
                    near = np.all(np.abs(rel @ rect.axes.T) <= rect.half + p.attach_margin, axis=1)
                    cand.max_height = max(cand.max_height, float(np.percentile(h[near], 98)))
                    loc = (points[:, :2] - rect.center) @ rect.axes.T
                    inside = np.all(np.abs(loc) <= np.maximum(rect.half - p.cell, 0.0), axis=1)
                    low_in = inside & (np.abs(h_all) < p.min_raise)
                    n_hole = len(np.unique(np.floor(points[low_in, :2] / p.cell).astype(int),
                                           axis=0)) if np.any(low_in) else 0
                    n_raised = len(np.unique(ij[idx], axis=0))
                    cand.holes = n_hole / max(n_hole + n_raised, 1)
            elif k == 2:
                ucells = np.unique(ij[idx], axis=0)
                touch = float(np.mean(_near(ucells, tall_cells, 1)))
                # the highest point anything at the panel's range reaches: the top of the
                # camera's view there, unless something taller (its posts) shows above it
                rng = np.linalg.norm(cxy - sensor_xy, axis=1)
                d_all = np.linalg.norm(pts[:, :2] - sensor_xy, axis=1)
                ring = (d_all >= rng.min() - 0.15) & (d_all <= rng.max() + 0.15)
                view_top = float(np.max(h[ring])) if np.any(ring) else float('inf')
                cand = _curtain_candidate(cxy, ch, rect, sensor_xy, tall_xy, p, touch, view_top)
                if cand is None:
                    continue     # a table top, a sign: not ours to cross, Nav2 avoids it
            if cand is not None:
                cands.append(cand)
            elif rejected is not None:
                rejected.append((rect, float(np.percentile(ch, 98)), len(idx)))
    return floor, cands


def wrap_angle(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def quat_to_yaw(x, y, z, w):
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def yaw_to_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def quat_to_matrix(x, y, z, w):
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        return np.eye(3)
    s = 2.0 / n
    return np.array([
        [1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
        [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
        [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)]])


def quat_to_roll_pitch(x, y, z, w):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    return roll, pitch


def odom_tilt_error(q_odom_base, up_in_base):
    """Degrees between gravity's up and the odom frame's z axis.

    q_odom_base: (x, y, z, w) of odom -> base_link. up_in_base: the up direction measured in
    base_link, e.g. the mean IMU linear acceleration while the dog stands still (it reads +g up).
    FAST-LIO keeps the attitude the dog had when it started as level: started on a tilted cell,
    odom stays tilted for the whole run (11.6 deg in the cells1 bag) and every height the
    detector and the costmaps measure is off by about distance * tan(tilt)."""
    u = np.asarray(up_in_base, dtype=float)
    n = np.linalg.norm(u)
    if n < 1e-9:
        return float('nan')
    up_odom = quat_to_matrix(*q_odom_base) @ (u / n)
    return math.degrees(math.acos(max(-1.0, min(1.0, float(up_odom[2])))))


def grid_snap_candidate(cand, grid, robot_xy, max_height=0.55):
    """A low raised candidate (a terrain tile, max_height under max_height) re-fitted to the
    course grid cell its footprint centre lies in: the entry on the middle of that cell's edge
    facing the dog, pointing in, face width and depth one cell. grid = ((x0, y0, yaw0),
    (xmin, xmax, ymin, ymax), cell) in the start frame (/mission/grid). Returns the candidate
    unchanged when it is tall, hanging, outside the grid or in the dog's own cell.

    Real box_one bags 25 Nov: the tile's front edge lies inside the Mid-360's ~1.3 m floor
    blind zone, so the tile was built from its far part and side faces: side-on (yaw +-82-88)
    in 3/13, split into 2-5 tracks in 8/13."""
    if cand.clearance > 0.0 or cand.max_height >= max_height:
        return cand
    (gx, gy, gyaw), (xmin, xmax, ymin, ymax), cell = grid
    c, s = math.cos(gyaw), math.sin(gyaw)

    def local(x, y):
        dx, dy = x - gx, y - gy
        return c * dx + s * dy, -s * dx + c * dy
    # the cell is the one the footprint's part nearest the dog lies in (0.05 m in from it):
    # a far half seen past the blind zone otherwise snapped into the plain cell beyond
    # (box_0512, box_0425: a phantom tile in (2, 0))
    fp = cand.footprint
    rel = np.asarray(robot_xy, float) - fp.center
    loc = np.clip(fp.axes @ rel, -fp.half, fp.half)
    near = fp.center + fp.axes.T @ loc
    to_c = fp.center - near
    n_ = float(np.linalg.norm(to_c))
    if n_ > 1e-6:
        near = near + to_c / n_ * min(0.05, n_)
    u, v = local(*near)
    # up to 0.15 m past the outline: on it (side faces on the side cell line, box_0422/0508/
    # 0529 at y -0.40 to -0.52 with the outline at -0.51)
    if not (xmin - 0.15 <= u <= xmax + 0.15 and ymin - 0.15 <= v <= ymax + 0.15):
        return cand
    u = min(max(u, xmin + 1e-3), xmax - 1e-3)
    v = min(max(v, ymin + 1e-3), ymax - 1e-3)
    i, j = math.floor((u - xmin) / cell), math.floor((v - ymin) / cell)
    # ... unless the footprint's centre lies well (0.25 m+) past that cell: then its centre's
    # cell. Real dog 26 Nov full2: the row 1 middle tile, seen diagonally from the left column,
    # snapped by its corner into the flat cell beyond (terrain_cell 1, entry (1.53,-1.02) yaw
    # 0), the same tile as course_step 33 from the other side: three failed line-ups
    cu_, cv_ = local(*fp.center)
    lo_u, lo_v = xmin + i * cell, ymin + j * cell
    past = max(lo_u - cu_, cu_ - (lo_u + cell), lo_v - cv_, cv_ - (lo_v + cell))
    if past > 0.25 and xmin <= cu_ <= xmax and ymin <= cv_ <= ymax:
        i, j = math.floor((cu_ - xmin) / cell), math.floor((cv_ - ymin) / cell)
    ru, rv = local(*robot_xy)
    if math.floor((ru - xmin) / cell) == i and math.floor((rv - ymin) / cell) == j:
        return cand
    cu, cv = xmin + (i + 0.5) * cell, ymin + (j + 0.5) * cell
    du, dv = ru - cu, rv - cv
    # the cell edge facing the dog: the axis it is further off along
    if abs(du) >= abs(dv):
        nu, nv = (1.0 if du > 0 else -1.0), 0.0
    else:
        nu, nv = 0.0, (1.0 if dv > 0 else -1.0)
    eu, ev = cu + nu * cell / 2, cv + nv * cell / 2
    ex, ey = gx + c * eu - s * ev, gy + s * eu + c * ev
    ox, oy = c * nu - s * nv, s * nu + c * nv          # outward, towards the dog
    mx, my = gx + c * cu - s * cv, gy + s * cu + c * cv
    out = replace(cand)
    out.entry_xy = np.array([ex, ey])
    out.direction = np.array([-ox, -oy])
    out.face_width = cell
    out.depth = cell
    out.footprint = Rect(center=np.array([mx, my]), axes=np.array([[-ox, -oy], [oy, -ox]]),
                         half=np.array([cell / 2, cell / 2]))
    return out
