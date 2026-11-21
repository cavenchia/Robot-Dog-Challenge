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
