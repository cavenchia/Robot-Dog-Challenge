"""drone_aim: the maths of aiming the dog at the drone target, without ROS (tested headless).

The final cell (booklet v5: the Drone Launch Area) has its wall towards the drone target left
out. So the LiDAR scan alone says roughly where the target is: the open side with the longest
clear view (the course side the dog walked in through has walls 1-2 m away, the hall beyond
the missing wall is far). The camera then refines the bearing if it can see the target.

Bearings are in radians in the robot frame, + = left (ROS convention).
"""

import math

import numpy as np


def wrap(a):
    """Angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def open_bearing(ranges, angle_min, angle_inc, open_dist=1.5, min_width_deg=20.0,
                 far_cap=6.0):
    """The bearing of the best open side in a LaserScan, or None.

    A beam is open when its range is past open_dist (inf / nan / 0 count as open: nothing hit
    within range_max). Open beams are grouped into runs (wrapping round at +-180 deg); a run
    narrower than min_width_deg is a gap between boards, not the missing wall. Each run scores
    width x mean clear range (capped at far_cap, so inf beams don't swamp it). Returns
    (bearing, width_rad, mean_range) of the best run's middle.
    """
    r = np.asarray(ranges, dtype=float)
    n = len(r)
    if n == 0 or angle_inc <= 0:
        return None
    clear = np.where(np.isfinite(r) & (r > 0.0), r, far_cap)
    clear = np.minimum(clear, far_cap)
    is_open = clear > open_dist
    if not is_open.any():
        return None
    full = n * angle_inc >= 2 * math.pi - 2 * angle_inc
    if is_open.all():
        return (0.0, n * angle_inc, float(clear.mean()))
    # start the walk on a closed beam, so a run that wraps round is not cut in two
    start = int(np.argmin(is_open)) if full else 0
    order = [(start + k) % n for k in range(n)] if full else list(range(n))
    runs, cur = [], []
    for i in order:
        if is_open[i]:
            cur.append(i)
        elif cur:
            runs.append(cur)
            cur = []
    if cur:
        runs.append(cur)
    best = None
    for run in runs:
        width = len(run) * angle_inc
        if math.degrees(width) < min_width_deg:
            continue
        mean = float(clear[run].mean())
        # middle angle, unwrapped along the run so a run across +-180 deg comes out right
        a0 = angle_min + run[0] * angle_inc
        centre = wrap(a0 + (len(run) - 1) * angle_inc / 2.0)
        score = width * mean
        if best is None or score > best[0]:
            best = (score, centre, width, mean)
    if best is None:
        return None
    return best[1:]


def pixel_bearing(px, width, hfov_deg):
    """Bearing (+ left) of image column px on a pinhole camera with this horizontal FOV."""
    f = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    return math.atan2((width / 2.0) - px, f)


def search_yaws(first=(), step_deg=30.0, span_deg=180.0):
    """Relative yaws (rad) to look along, in order: the given first guesses, then steps out
    either side of the last guess (the open side, the strongest one; straight ahead without
    any), +step, -step, +2 step ... up to span_deg each way. Looking near the best guess first
    keeps the turning small."""
    out = [wrap(a) for a in first]
    base = out[-1] if out else 0.0
    if not out:
        out.append(0.0)
    k = 1
    while k * step_deg <= span_deg + 1e-6:
        for s in (1, -1):
            a = wrap(base + s * math.radians(k * step_deg))
            if all(abs(wrap(a - b)) > math.radians(step_deg) / 3 for b in out):
                out.append(a)
        k += 1
    return out


# ---------------------------------------------------------------- target finders (need cv2)

def parse_hsv_ranges(spec):
    """'h0,s0,v0,h1,s1,v1;...' -> [((h0,s0,v0),(h1,s1,v1)), ...] (OpenCV HSV, H 0-179)."""
    out = []
    for part in str(spec).split(';'):
        part = part.strip()
        if not part:
            continue
        v = [int(float(x)) for x in part.split(',')]
        if len(v) != 6:
            raise ValueError(f'hsv range needs 6 numbers: {part!r}')
        out.append((tuple(v[:3]), tuple(v[3:])))
    return out


def find_colour(bgr, hsv_ranges, min_area=400):
    """Largest blob in any of the HSV ranges: (cx, cy, area) in pixels, or None."""
    import cv2
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = None
    for lo, hi in hsv_ranges:
        m = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        mask = m if mask is None else cv2.bitwise_or(mask, m)
    if mask is None:
        return None
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, _, stats, cents = cv2.connectedComponentsWithStats(mask)
    if n <= 1:
        return None
    i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    area = int(stats[i, cv2.CC_STAT_AREA])
    if area < min_area:
        return None
    return float(cents[i][0]), float(cents[i][1]), area


def find_glow(bgr, sat=130, val=150, min_area=40, min_round=0.6, min_fill=0.6):
    """The lit ball in ANY colour (caven 27 Nov: it changes colour): the roundest bright,
    strongly saturated blob, as (cx, cy, diameter_px), or None. The warm-lit hall itself is
    only ~90-100 saturated; the lit ball is ~200 (real photos 27 Nov, ball found in 8/8 at
    320 and 640 wide, also with its hue turned 60 and 120 deg)."""
    import cv2
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, np.array((0, sat, val), np.uint8), np.array((179, 255, 255), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for c in cs:
        a = cv2.contourArea(c)
        if a < min_area:
            continue
        (cx, cy), r = cv2.minEnclosingCircle(c)
        per = cv2.arcLength(c, True)
        rnd = 4 * math.pi * a / (per * per) if per else 0.0
        fill = a / (math.pi * r * r) if r else 0.0
        if rnd < min_round or fill < min_fill:
            continue
        score = a * rnd * fill
        if best is None or score > best[0]:
            best = (score, float(cx), float(cy), float(2 * r))
    return None if best is None else best[1:]


def find_aruco(bgr, dict_name='DICT_4X4_50', ids=()):
    """Centre (cx, cy, side_px) of the first ArUco / AprilTag marker (with an id in ids, if
    given), or None. dict_name is a cv2.aruco constant, e.g. DICT_APRILTAG_36h11."""
    import cv2
    aruco = cv2.aruco
    d = aruco.getPredefinedDictionary(getattr(aruco, dict_name))
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    if hasattr(aruco, 'ArucoDetector'):
        corners, found, _ = aruco.ArucoDetector(d, aruco.DetectorParameters()).detectMarkers(gray)
    else:                                   # OpenCV < 4.7 (Ubuntu 22.04 apt)
        corners, found, _ = aruco.detectMarkers(gray, d)
    if found is None:
        return None
    best = None
    for c, i in zip(corners, found.flatten()):
        if ids and int(i) not in ids:
            continue
        pts = c.reshape(-1, 2)
        side = float(np.linalg.norm(pts[0] - pts[1]))
        if best is None or side > best[2]:
            best = (float(pts[:, 0].mean()), float(pts[:, 1].mean()), side)
    return best


# ---------------------------------------------------------------- the ball, by LiDAR

def find_ball(pts, floor_z=-0.365, bottom=2.0, diameter=1.5, min_range=4.0, max_range=30.0,
              expect_range=15.0, hint=None, hint_tol_deg=70.0, cell=0.5, min_points=4,
              clear_below=1.5):
    """The hanging target ball in a LiDAR cloud, or None.

    pts: Nx3 in a level frame centred on the dog (base_flat), floor at floor_z. The target
    (caven 2026-11-22): a ball about 1.5 m across, its bottom 2 m above the floor, ~15 m from
    the launch box. The dog's camera looks 20 deg down and can't see it; the Mid-360 (about
    -22..+37 deg on the dog) can. What sets it apart in the hall: a lump of returns between
    bottom and bottom + diameter (+-0.4 m) above the floor, 0.5-2.4 m across, with NO returns
    under it between 0.3 m and clear_below above the floor (pillars, walls and people reach
    down) and next to nothing in the 1.5 m above it (balcony fronts and wall tops go on up).

    Returns (bearing rad + left, horizontal range m, centre height above floor m, points),
    the cluster nearest expect_range (and within hint_tol_deg of hint, a bearing, if given).
    """
    p = np.asarray(pts, dtype=float).reshape(-1, 3)
    if len(p) == 0:
        return None
    h = p[:, 2] - floor_z
    r = np.hypot(p[:, 0], p[:, 1])
    inr = (r >= min_range) & (r <= max_range)
    lo, hi = bottom - 0.4, bottom + diameter + 0.4
    band = p[inr & (h >= lo) & (h <= hi)]
    under = p[inr & (h >= 0.3) & (h <= clear_below)]
    above = p[inr & (h > hi) & (h <= hi + 1.5)]
    if len(band) < min_points:
        return None
    # group the band points into connected 0.5 m grid cells
    keys = np.floor(band[:, :2] / cell).astype(int)
    cells = {}
    for i, k in enumerate(map(tuple, keys)):
        cells.setdefault(k, []).append(i)
    under_cells = set(map(tuple, np.floor(under[:, :2] / cell).astype(int))) if len(under) \
        else set()
    above_count = {}
    for k in map(tuple, np.floor(above[:, :2] / cell).astype(int)):
        above_count[k] = above_count.get(k, 0) + 1
    seen, found = set(), []
    for start in cells:
        if start in seen:
            continue
        stack, members = [start], []
        seen.add(start)
        while stack:
            c = stack.pop()
            members.append(c)
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    n = (c[0] + dx, c[1] + dy)
                    if n in cells and n not in seen:
                        seen.add(n)
                        stack.append(n)
        idx = [i for c in members for i in cells[c]]
        if len(idx) < min_points:
            continue
        q = band[idx]
        span = float(np.max(np.ptp(q[:, :2], axis=0)))
        if span < 0.3 or span > diameter + 0.9:
            continue
        # something standing under it: a pillar, a wall, a person, a balcony front
        if any((c[0] + dx, c[1] + dy) in under_cells
               for c in members for dx in (-1, 0, 1) for dy in (-1, 0, 1)):
            continue
        # something carrying on above it: a balcony front or a wall top (the ball hangs on
        # a thin line, a return or two at most)
        if sum(above_count.get((c[0] + dx, c[1] + dy), 0)
               for c in members for dx in (-1, 0, 1) for dy in (-1, 0, 1)) >= 3:
            continue
        cx, cy = float(q[:, 0].mean()), float(q[:, 1].mean())
        b = math.atan2(cy, cx)
        if hint is not None and abs(wrap(b - hint)) > math.radians(hint_tol_deg):
            continue
        found.append((abs(math.hypot(cx, cy) - expect_range), b, math.hypot(cx, cy),
                      float((q[:, 2] - floor_z).mean()), len(idx)))
    if not found:
        return None
    best = min(found)
    return best[1:]


# ---------------------------------------------------------------- the ball, by camera

def find_ball_image(bgr, min_px=6, max_px=200, top_frac=0.6, min_round=0.55,
                    dv=35, sat=90):
    """The target ball in a level colour image: (cx, cy, diameter_px), or None.

    caven 2026-11-24: a giant grey or glowing ball, 1.5 m across, centre 2 m up, 15 m away,
    in white surroundings. So: pixels that are clearly darker or brighter than the white
    background (|V - median V| > dv, a grey ball) or strongly coloured (S > sat, a lit one),
    grouped into blobs; the ball is a round blob (area / circle-of-its-width > min_round, aspect
    0.6-1.6), min_px-max_px wide, in the top top_frac of the picture (it hangs above a level
    camera: ~6 deg up at 15 m). Walls and boards are long, the floor is at the bottom.
    The largest such blob wins."""
    import cv2
    h, w = bgr.shape[:2]
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    top = int(h * top_frac)
    v = hsv[:top, :, 2].astype(np.int16)
    s = hsv[:top, :, 1]
    bg = int(np.median(v))
    mask = ((np.abs(v - bg) > dv) | ((s > sat) & (v > 60))).astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    n, lab, stats, cents = cv2.connectedComponentsWithStats(mask)
    best = None
    for i in range(1, n):
        x, y, bw, bh, area = stats[i]
        if bw < min_px or bw > max_px or not 0.6 <= bh / max(bw, 1) <= 1.6:
            continue
        if x == 0 or x + bw >= w:
            continue                    # cut by the picture's side: aim from a fuller view
        d = (bw + bh) / 2.0
        if area / (math.pi * d * d / 4.0) < min_round:
            continue
        if best is None or area > best[3]:
            best = (float(cents[i][0]), float(cents[i][1]), float(d), int(area))
    return best[:3] if best else None
