"""terrain_classifier: what kind of terrain cell is straight ahead? (group 14, branch only)

Input: depth-camera points ahead of the dog (robot frame, u forward, v left, h = height above the
floor the dog stands on). Output: troughs / triangles / blocks / step / flat, with a score, or
'unknown' and the reason. No ROS and no other package needed (numpy only), so it runs on a
rosbag replay (terrain_replay.py) and inside the live node (terrain_auto.py) the same way.

How it decides. The points become a 3 cm height map of the floor ahead. The cell starts where the
height stays above `min_raise` (4 cm). In the 1.2 m after that edge it measures:

  * planar windows: 30 cm windows, each fitted with a plane. A smooth plane with a 8-32 degree
    slope is a ramp; a smooth level one is a flat top; anything rough is neither.
  * dips: how many times the middle profile drops 6 cm or more below its rim level for 10 cm or
    more, and how uniform the cell is across that direction (troughs run in straight lines).
  * the entry step (first 15 cm) and the spread of heights (level top: nearly 0).

  troughs    two or more dips, uniform along the trough          (about 10 cm deep, 17-25 cm wide)
  triangles  a good share of windows are smooth 8-32 degree ramps (two wedges, 15-20 degrees)
  blocks     mostly rough windows, uneven in both directions       (15 cm cubes, tops differ by 2.5-10 cm)
  step       level top, entry step of at least 5 cm, no dips       (the course base, a plain tile)
  flat       nothing above 4 cm ahead

The numbers come from the measurements in notes/obstacles.md and the lab sample layout. They have
been checked on SYNTHETIC scenes only (test_terrain_classifier.py), not yet on real bags: replay your
bags with terrain_replay.py and adjust ClassifierParams from what it prints.

It is only meant for a cell seen squarely from about 1.1-1.6 m. From further off the troughs and the
course edge look the same (the notes say so too), and from the side the rules still hold but the
edge skew is large; `features['edge_skew_deg']` says how far from square the dog is.
"""

import math
import warnings
from collections import Counter, deque
from dataclasses import dataclass

import numpy as np

KINDS = ('troughs', 'triangles', 'blocks', 'step', 'flat')


@dataclass
class ClassifierParams:
    cell: float = 0.03               # height-map cell (m)
    x_min: float = 0.30              # region ahead of the dog (m): closest and furthest
    x_max: float = 2.40
    half_width: float = 0.50         # and how far to each side
    lane_half: float = 0.35          # the centre lane used to find the cell's edge
    max_height: float = 0.60         # above this is a wall or a person, not terrain
    min_points_cell: int = 2         # fewer points than this: no data in that cell
    min_raise: float = 0.04          # the cell starts where the height stays above this
    roi_depth: float = 1.20          # how far past the edge is measured
    min_roi_depth: float = 0.30
    window: int = 10                 # plane-fit window (cells): 30 cm
    window_stride: int = 5
    window_valid: float = 0.70       # share of the window that must have data
    planar_rms: float = 0.012        # plane-fit residual below this counts as smooth (m)
    ramp_deg: tuple = (8.0, 32.0)    # smooth and this steep: a ramp
    level_deg: float = 6.0           # smooth and flatter than this: a level top
    dip_depth: float = 0.06          # a dip is this far below the rim level ...
    dip_min_len: float = 0.10        # ... for at least this long
    dip_wall: float = 0.04           # and with walls at least this steep (jump between 2 cells)
    trough_lateral_max: float = 0.035  # troughs: height spread along the dip line (p90-p10)
    min_dips: int = 2
    step_min: float = 0.05
    step_top_spread: float = 0.035
    min_score: float = 0.5           # best score needed ...
    margin: float = 0.15             # ... and this far ahead of the second best
    max_edge_dist: float = 1.8       # no verdict on a cell further off than this (m)


@dataclass
class Guess:
    kind: str                        # one of KINDS, or 'unknown'
    score: float
    scores: dict
    features: dict
    reason: str = ''


def _nan_quiet():
    w = warnings.catch_warnings()
    w.__enter__()
    warnings.simplefilter('ignore', RuntimeWarning)
    return w


def height_map(u, v, h, p):
    """Median height per cell; NaN where a cell has fewer than min_points_cell points."""
    nu = int(round((p.x_max - p.x_min) / p.cell))
    nv = int(round(2 * p.half_width / p.cell))
    H = np.full((nu, nv), np.nan)
    u, v, h = np.asarray(u), np.asarray(v), np.asarray(h)
    iu = np.floor((u - p.x_min) / p.cell).astype(int)
    iv = np.floor((v + p.half_width) / p.cell).astype(int)
    ok = (iu >= 0) & (iu < nu) & (iv >= 0) & (iv < nv) & (h < p.max_height) & (h > -0.15)
    if not ok.any():
        return H
    key, hh = iu[ok] * nv + iv[ok], h[ok]
    order = np.argsort(key, kind='stable')
    key, hh = key[order], hh[order]
    uniq, start, count = np.unique(key, return_index=True, return_counts=True)
    for k, s, c in zip(uniq, start, count):
        if c >= p.min_points_cell:
            H[k // nv, k % nv] = np.median(hh[s:s + c])
    return H


def smooth(H):
    """3x3 median over the cells that have data; cells without data stay empty."""
    pad = np.pad(H, 1, constant_values=np.nan)
    stack = np.stack([pad[i:i + H.shape[0], j:j + H.shape[1]] for i in range(3) for j in range(3)])
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        out = np.nanmedian(stack, axis=0)
    out[np.isnan(H)] = np.nan
    return out


def find_edge(H, p):
    """Row index where the centre lane first stays above min_raise for 2 rows (6 cm: a trough
    cell's front rim is only a 3-6 cm strip), or None. Use the unsmoothed map: the 3x3 median
    would wipe such a thin strip out."""
    c0, lane = H.shape[1] // 2, int(round(p.lane_half / p.cell))
    L = H[:, c0 - lane:c0 + lane]
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        P = np.nanmedian(L, axis=1)
    P[np.isfinite(L).mean(axis=1) < 0.4] = np.nan
    for i in range(len(P) - 1):
        w = P[i:i + 2]
        if np.all(np.isfinite(w)) and np.all(w >= p.min_raise):
            return i
    return None


def edge_skew_deg(H, p):
    """How far the cell's front edge is turned from square to the dog (0 = square), or None."""
    nv = H.shape[1]
    vs = (np.arange(nv) + 0.5) * p.cell - p.half_width
    us, vv = [], []
    for j in range(nv):
        if abs(vs[j]) > 0.45:
            continue
        col = H[:, j]
        for i in range(len(col) - 1):
            if col[i] >= p.min_raise and col[i + 1] >= p.min_raise:   # NaN compares False
                us.append(p.x_min + i * p.cell)
                vv.append(vs[j])
                break
    if len(us) < 8:
        return None
    us, vv = np.array(us), np.array(vv)
    keep = np.abs(us - np.median(us)) < 0.15          # drop columns whose edge is far off
    if keep.sum() < 8:
        return None
    return math.degrees(math.atan(np.polyfit(vv[keep], us[keep], 1)[0]))


def window_stats(roi, p):
    """(plane residual rms, slope deg) of every window with enough data."""
    w, st = p.window, p.window_stride
    out = []
    if roi.shape[0] < w:
        return out
    uu, vv = np.mgrid[0:w, 0:w]
    for i in range(0, roi.shape[0] - w + 1, st):
        for j in range(0, roi.shape[1] - w + 1, st):
            blk = roi[i:i + w, j:j + w]
            ok = np.isfinite(blk)
            if ok.mean() < p.window_valid:
                continue
            A = np.column_stack([uu[ok] * p.cell, vv[ok] * p.cell, np.ones(ok.sum())])
            coef, *_ = np.linalg.lstsq(A, blk[ok], rcond=None)
            res = blk[ok] - A @ coef
            out.append((float(np.sqrt(np.mean(res ** 2))),
                        math.degrees(math.atan(math.hypot(coef[0], coef[1])))))
    return out


def count_dips(profile, p):
    """Number of trough-like dips in a 1-D profile: runs at least dip_depth below the rim level
    for dip_min_len or more, whose walls are steep (a jump of dip_wall or more between two
    neighbouring cells on the way in, and on the way out unless the cell ends there). A ramp
    also goes below the rim level, but gradually, so it is not counted."""
    ok = np.isfinite(profile)
    if ok.sum() < 8:
        return 0
    rim = np.percentile(profile[ok], 85)
    low = ok & (profile < rim - p.dip_depth)
    need = max(2, int(round(p.dip_min_len / p.cell)))
    n, a = 0, None
    for i, x in enumerate(np.append(low, False)):
        if x and a is None:
            a = i
        elif not x and a is not None:
            b = i
            if b - a >= need:
                wall_in = a > 0 and profile[a - 1] - profile[a] >= p.dip_wall
                wall_out = b >= len(profile) or profile[b] - profile[b - 1] >= p.dip_wall
                if wall_in and wall_out:
                    n += 1
            a = None
    return n


def _spread(roi, axis):
    """Median p90-p10 of the heights along `axis` (1: across the cell, per row)."""
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        hi, lo = np.nanpercentile(roi, 90, axis=axis), np.nanpercentile(roi, 10, axis=axis)
        d = hi - lo
        return float(np.nanmedian(d)) if np.isfinite(d).any() else float('nan')


def classify_height_map(H, p, raw=None):
    """`H`: the smoothed height map; `raw`: the same before smoothing, used to find the edge."""
    raw = H if raw is None else raw
    feat = {}
    unknown = lambda why: Guess('unknown', 0.0, {}, feat, why)   # noqa: E731
    skew = edge_skew_deg(raw, p)
    feat['edge_skew_deg'] = None if skew is None else round(skew, 1)
    edge = find_edge(raw, p)
    if edge is None:
        c0, lane = H.shape[1] // 2, int(round(p.lane_half / p.cell))
        cover = float(np.isfinite(H[:, c0 - lane:c0 + lane]).mean())
        feat['coverage'] = round(cover, 2)
        if cover >= 0.5:
            return Guess('flat', 1.0, {'flat': 1.0}, feat, 'nothing above %.0f cm ahead'
                         % (p.min_raise * 100))
        return unknown('too little data ahead of the dog')
    edge_dist = p.x_min + edge * p.cell
    feat['edge_dist'] = round(edge_dist, 2)
    if edge_dist > p.max_edge_dist:
        return unknown(f'edge {edge_dist:.1f} m away: only judged inside {p.max_edge_dist:.1f} m')
    i1 = min(H.shape[0], edge + int(round(p.roi_depth / p.cell)))
    roi = H[edge:i1]
    if roi.shape[0] * p.cell < p.min_roi_depth:
        return unknown('not enough of the cell is in view')
    c0, lane = H.shape[1] // 2, int(round(p.lane_half / p.cell))
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        entry = float(np.nanmedian(H[edge:edge + 5, c0 - lane:c0 + lane]))
        vals = roi[np.isfinite(roi)]
        top_spread = float(np.percentile(vals, 90) - np.percentile(vals, 10)) if len(vals) else 0
        prof_u = np.nanmedian(roi, axis=1)
        prof_v = np.nanmedian(roi, axis=0)
    wins = window_stats(roi, p)
    if len(wins) < 3:
        return unknown('too few windows with data in the cell')
    rms = np.array([w[0] for w in wins])
    slope = np.array([w[1] for w in wins])
    planar = rms < p.planar_rms
    ramp_share = float(np.mean(planar & (slope >= p.ramp_deg[0]) & (slope <= p.ramp_deg[1])))
    level_share = float(np.mean(planar & (slope < p.level_deg)))
    rough_share = float(np.mean(~planar))
    dips_u, dips_v = count_dips(prof_u, p), count_dips(prof_v, p)
    lat_u, lat_v = _spread(roi, 1), _spread(roi, 0)       # across v per row / along u per column
    n_dips, lat = (dips_u, lat_u) if dips_u >= dips_v else (dips_v, lat_v)
    if not np.isfinite(lat):
        lat = 1.0
    feat.update(entry_step=round(entry, 3), top_spread=round(top_spread, 3),
                ramp_share=round(ramp_share, 2), level_share=round(level_share, 2),
                rough_share=round(rough_share, 2), dips=int(n_dips), dip_axis='u' if dips_u >= dips_v else 'v',
                lateral_spread=round(lat, 3), windows=len(wins))

    scores = dict.fromkeys(KINDS, 0.0)
    if n_dips >= p.min_dips and lat <= 2 * p.trough_lateral_max:
        scores['troughs'] = min(1.0, n_dips / 3.0) * (1.0 - min(1.0, lat / (2 * p.trough_lateral_max)))
    # blocks read as ramps is the costly mistake (General on 15 cm steps), so a cell that is
    # mostly rough never scores as triangles
    if ramp_share >= 0.2 and rough_share < 0.35 and scores['troughs'] < 0.5:
        scores['triangles'] = min(1.0, ramp_share / 0.35)
    irregular = min(lat_u, lat_v) if np.isfinite(lat_u) and np.isfinite(lat_v) else 0.0
    if rough_share >= 0.35 and ramp_share < 0.2 and scores['troughs'] < 0.5:
        scores['blocks'] = min(1.0, rough_share / 0.6) * min(1.0, irregular / 0.05)
    if entry >= p.step_min and level_share >= 0.7 and top_spread <= p.step_top_spread and n_dips == 0:
        scores['step'] = level_share
    ranked = sorted(scores.items(), key=lambda kv: -kv[1])
    (best, s1), (_, s2) = ranked[0], ranked[1]
    if s1 < p.min_score:
        return Guess('unknown', s1, scores, feat, 'no type scores %.2f or more' % p.min_score)
    if s1 - s2 < p.margin:
        return Guess('unknown', s1, scores, feat, f'{best} and {ranked[1][0]} are too close')
    return Guess(best, s1, scores, feat, '')


def classify_points(u, v, h, p=None):
    """Classify from points in the robot frame (u forward, v left, h above the dog's floor)."""
    p = p or ClassifierParams()
    raw = height_map(u, v, h, p)
    return classify_height_map(smooth(raw), p, raw)


def floor_height(u, v, z, p=None):
    """Height (same frame as z) of the floor under the dog, from the points just ahead of its
    feet: the repo's own estimator when it can be imported, else the 10th percentile of the
    points 0.25-0.9 m ahead. NaN when too few points are there. The floor must be in view before
    the cell: with the edge closer than about 0.3 m the cell top would be taken for the floor."""
    u, v, z = np.asarray(u), np.asarray(v), np.asarray(z)
    try:
        from .geometry import DetectorParams, estimate_floor_near
        fz = estimate_floor_near(u, v, z, DetectorParams())
        if np.isfinite(fz):
            return float(fz)
    except Exception:
        pass
    near = (u > 0.25) & (u < 0.90) & (np.abs(v) < 0.40)
    if np.count_nonzero(near) < 50:
        return float('nan')
    return float(np.percentile(z[near], 10))


def depth_to_points(img, K, stride=1, scale=0.001):
    """Camera-frame points (x right, y down, z forward) from a 16-bit depth image in mm. K is the
    camera_info K (9 values), stride the pixel step of the image kept (the bags keep every 2nd)."""
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    row, col = np.nonzero(img)
    z = img[row, col].astype(np.float64) * scale
    uu, vv = col * stride, row * stride
    return np.column_stack([(uu - cx) * z / fx, (vv - cy) * z / fy, z])


def to_robot_frame(pts_world, robot_xy, robot_yaw):
    """u forward, v left of the robot, from points in a level world frame."""
    dx, dy = pts_world[:, 0] - robot_xy[0], pts_world[:, 1] - robot_xy[1]
    c, s = math.cos(robot_yaw), math.sin(robot_yaw)
    return c * dx + s * dy, -s * dx + c * dy


class Voter:
    """Smooth the verdicts: the last `n` guesses must contain `need` known ones, and the top kind
    at least `share` of them."""

    def __init__(self, n=10, need=5, share=0.6):
        self.n, self.need, self.share = n, need, share
        self.recent = deque(maxlen=n)

    def add(self, guess):
        self.recent.append(guess)

    def decision(self):
        known = [g for g in self.recent if g.kind != 'unknown']
        if len(known) < self.need:
            return None
        kind, count = Counter(g.kind for g in known).most_common(1)[0]
        if count / len(known) < self.share:
            return None
        mine = [g for g in known if g.kind == kind]

        def med(key):
            vals = [g.features[key] for g in mine if g.features.get(key) is not None]
            return float(np.median(vals)) if vals else None
        return {'kind': kind, 'share': count / len(known), 'count': len(known),
                'edge_dist': med('edge_dist'), 'edge_skew_deg': med('edge_skew_deg'),
                'entry_step': med('entry_step'),
                'score': float(np.mean([g.score for g in mine]))}
