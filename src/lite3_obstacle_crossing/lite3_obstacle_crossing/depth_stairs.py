"""DEPTH_STAIRS: what the depth camera sees straight ahead at the stairs line-up spot.

Taken from tools/bag_replay/stairs_depth.py (3747026), checked on the real dog 26 Nov (bag
stairsdepth): square-on at 0.76 m "first step 0.25 m @ 0.14 m, centre -0.04", stairs-like 37/41;
the kitchen unit at 1.1 m a 0.40 m first face, box/wall 34/36, never stairs-like.

frame_verdict(x, y, z) takes one cloud's points in the dog's heading frame measured from the
camera (x ahead, y left, z up from any origin: the floor is found here) and gives
('stairs' | 'box' | 'unclear', first step distance, first step height, centre or None, edge deg
or None). majority() folds several frames into one verdict. Used next to STAIRS_CHECK in
crossing_manager.stairs_check, never instead of it. LITE3_DEPTH_STAIRS=false turns it off.
"""
import math
from collections import Counter

import numpy as np


def frame_verdict(x, y, z):
    near = (x > 0.1) & (x < 2.0) & (np.abs(y) < 1.0)
    if near.sum() < 200:
        return None
    z = z - np.percentile(z[near], 3)
    strip = near & (np.abs(y) < 0.30)
    bins = np.arange(0.2, 1.81, 0.05)
    prof = []
    for lo, hi in zip(bins[:-1], bins[1:]):
        sel = strip & (x >= lo) & (x < hi)
        prof.append(np.percentile(z[sel], 90) if sel.sum() >= 5 else np.nan)
    prof = np.array(prof)
    up = np.where(~np.isnan(prof) & (prof > 0.08))[0]
    if not len(up):
        return ('unclear', None, None, None, None)
    x0, h0 = float(bins[up[0]]), float(prof[up[0]])
    # plateaus: runs of 2+ bins within 3 cm, up to first step + 0.5 m, stopping at the first
    # one over 0.35 m
    plats, run = [], []
    end = np.searchsorted(bins, x0 + 0.5)
    for h in prof[up[0]:end]:
        if np.isnan(h):
            continue
        if run and abs(h - np.mean(run)) > 0.03:
            if len(run) >= 2:
                plats.append(float(np.mean(run)))
            run = []
        run.append(h)
    if len(run) >= 2:
        plats.append(float(np.mean(run)))
    for i, p in enumerate(plats):
        if p > 0.35:
            plats = plats[:i + 1]
            break
    # width / centre on the second tread's band (the first one also catches the course base)
    band = plats[1] if len(plats) > 1 and plats[1] <= 0.35 else h0
    sel = near & (x > x0) & (x < x0 + 0.6) & (np.abs(z - band) < 0.04) & (np.abs(y) < 0.7)
    centre = None
    if sel.sum() > 20:
        centre = float((np.percentile(y[sel], 97) + np.percentile(y[sel], 3)) / 2)
    face = near & (z > 0.06) & (z < h0 + 0.04) & (x > x0 - 0.1) & (x < x0 + 0.3) & \
        (np.abs(y) < 0.5)
    ys, xs = [], []
    for yb in np.arange(-0.5, 0.5, 0.05):
        m2 = face & (y >= yb) & (y < yb + 0.05)
        if m2.sum() >= 3:
            ys.append(yb + 0.025)
            xs.append(np.percentile(x[m2], 5))
    edge = math.degrees(math.atan(-np.polyfit(ys, xs, 1)[0])) if len(ys) >= 5 else None
    rising = all(b > a for a, b in zip(plats, plats[1:]))
    if h0 <= 0.25 and len(plats) >= 2 and rising:
        v = 'stairs'
    elif h0 > 0.35:
        v = 'box'
    else:
        v = 'unclear'
    return (v, x0, h0, centre, edge)


def majority(frames):
    """(verdict, count, n, medians dict) over the frames' verdicts (None frames skipped)."""
    fr = [f for f in frames if f is not None]
    if not fr:
        return ('unclear', 0, 0, {})
    v, k = Counter(f[0] for f in fr).most_common(1)[0]
    if k * 2 <= len(fr):
        v = 'unclear'           # no majority
    same = [f for f in fr if f[0] == v] or fr

    def med(i):
        vals = [f[i] for f in same if f[i] is not None]
        return float(np.median(vals)) if vals else None
    return (v, k, len(fr), {'step': med(1), 'height': med(2), 'centre': med(3),
                            'edge': med(4)})


def log_line(res):
    v, k, n, m = res

    def f(val, fmt):
        return '?' if val is None else format(val, fmt)
    name = {'stairs': 'stairs-like', 'box': 'box/wall-like', 'unclear': 'unclear'}[v]
    return (f'DEPTH_STAIRS: {name} {k}/{n}, first step {f(m.get("step"), ".2f")} m @ '
            f'{f(m.get("height"), ".2f")} m, centre {f(m.get("centre"), "+.2f")}, edge '
            f'{f(m.get("edge"), "+.1f")} deg')
