"""Camera geometry and the cheap detectors behind scene_spotter (no ROS in here, so it tests on
saved frames).

The live spotter has to turn "something in the picture" into what the mission wants on
/objectives/seen: range and bearing from the camera, and which way the panel faces
(docs/LOCATION_REPORT.md). The Gemini 335 depth image gives the range; a straight line fitted to
the depth points of the wall around the detection gives the wall's facing.

Frames: base_link x forward, y left, z up. The camera (camera_link) sits CAM_X ahead and CAM_Z
above base_link, pitched CAM_PITCH down (unit 07 static TF, 2026-11-03). Optical frame: X right,
Y down, Z along the lens.
"""

import math

import numpy as np

CAM_X, CAM_Z, CAM_PITCH = 0.252, 0.074, math.radians(20.0)
REPORT_X = 0.25          # the mission measures range/bearing from 0.25 m ahead of base_link

# ---------------------------------------------------------------------------- the camera


class Intrinsics:
    """Pinhole intrinsics. From sensor_msgs/CameraInfo (K), or a guess from the field of view
    (Gemini 335 colour about 86 x 55 deg, depth about 90 x 65 deg)."""

    def __init__(self, w, h, fx, fy, cx, cy):
        self.w, self.h, self.fx, self.fy, self.cx, self.cy = w, h, fx, fy, cx, cy

    @classmethod
    def from_fov(cls, w, h, hfov_deg=86.0):
        fx = (w / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
        return cls(w, h, fx, fx, w / 2.0, h / 2.0)

    @classmethod
    def from_camera_info(cls, msg):
        k = msg.k
        if not k[0]:
            return None
        return cls(msg.width, msg.height, k[0], k[4], k[2], k[5])

    def scaled(self, w, h):
        """The same camera for an image resized to w x h."""
        sx, sy = w / self.w, h / self.h
        return Intrinsics(w, h, self.fx * sx, self.fy * sy, self.cx * sx, self.cy * sy)

    def ray(self, u, v):
        """Optical-frame direction (X, Y, 1) through pixel (u, v)."""
        return (u - self.cx) / self.fx, (v - self.cy) / self.fy

    def pixel(self, rx, ry):
        return self.cx + rx * self.fx, self.cy + ry * self.fy



def qr_detectors():
    """OpenCV's QR detectors available here. QRCodeDetectorAruco (more robust on small or tilted
    codes) only exists from OpenCV 4.8; Ubuntu 22.04's python3-opencv is 4.5.4, where using it
    crashed scene_spotter at start (found 2026-11-20)."""
    import cv2
    dets = [cv2.QRCodeDetector()]
    if hasattr(cv2, 'QRCodeDetectorAruco'):
        dets.append(cv2.QRCodeDetectorAruco())
    return dets

def optical_to_base(X, Y, Z, pitch=CAM_PITCH, cam_x=CAM_X, cam_z=CAM_Z, base_height=0.30):
    """Optical-frame point(s) -> (forward, left, height above the floor) in base_link terms.
    Works on numpy arrays."""
    c, s = math.cos(pitch), math.sin(pitch)
    fwd = Z * c - Y * s + cam_x
    left = -X
    up = -Z * s - Y * c + cam_z + base_height
    return fwd, left, up


def depth_in_meters(depth, encoding):
    """sensor_msgs/Image depth as float32 metres (16UC1 is mm, 32FC1 is m); 0 = no reading."""
    d = depth.astype(np.float32)
    if encoding.upper() in ('16UC1', 'MONO16'):
        d *= 0.001
    d[~np.isfinite(d)] = 0.0
    return d


def box_points(box, color, depth_m, dcam, pad=0.0, step=4):
    """3D optical-frame points of the depth image inside a colour-image box (u1, v1, u2, v2),
    widened by pad x its size. Colour and depth are not registered on the Gemini driver by
    default; the 2 cm baseline is ignored and the box is mapped through the rays, which is
    within a few pixels at 0.5-3.5 m. Returns an N x 3 array (X, Y, Z)."""
    u1, v1, u2, v2 = box
    w, h = u2 - u1, v2 - v1
    u1, u2 = u1 - pad * w, u2 + pad * w
    v1, v2 = v1 - pad * h * 0.3, v2 + pad * h * 0.3
    (ax, ay), (bx, by) = color.ray(u1, v1), color.ray(u2, v2)
    du1, dv1 = dcam.pixel(ax, ay)
    du2, dv2 = dcam.pixel(bx, by)
    H, W = depth_m.shape[:2]
    i1, i2 = int(max(0, min(dv1, dv2))), int(min(H, max(dv1, dv2) + 1))
    j1, j2 = int(max(0, min(du1, du2))), int(min(W, max(du1, du2) + 1))
    if i2 <= i1 or j2 <= j1:
        return np.zeros((0, 3))
    vv, uu = np.mgrid[i1:i2:step, j1:j2:step]
    z = depth_m[i1:i2:step, j1:j2:step]
    ok = (z > 0.15) & (z < 6.0)
    z, uu, vv = z[ok], uu[ok], vv[ok]
    X = (uu - dcam.cx) / dcam.fx * z
    Y = (vv - dcam.cy) / dcam.fy * z
    return np.column_stack([X, Y, z])


def wall_facing(fwd, left):
    """Fit a straight wall to floor-plane points (forward, left): the direction the wall faces
    towards the dog (rad, from the dog's heading; pi = facing straight back at the dog) and the
    RMS distance of the points from the line (m). None if too few points."""
    if len(fwd) < 12:
        return None
    P = np.column_stack([fwd, left])
    c = P.mean(axis=0)
    _, s, vt = np.linalg.svd(P - c, full_matrices=False)
    t = vt[0]                       # along the wall
    n = np.array([-t[1], t[0]])     # its normal
    if n @ (np.array([REPORT_X, 0.0]) - c) < 0:   # point it back towards the camera
        n = -n
    rms = s[1] / math.sqrt(len(P))
    return math.atan2(n[1], n[0]), float(rms)


def locate(box, color, depth_m, dcam, base_height=0.30, pad=0.6):
    """Where a panel seen in colour box (u1, v1, u2, v2) is: dict(range, bearing_deg, face_deg,
    top, flat) relative to REPORT_X ahead of base_link, or None without depth there.
    face_deg defaults to square on (bearing + 180) when the wall fit is poor."""
    inner = box_points(box, color, depth_m, dcam, pad=0.0)
    if len(inner) < 6:
        return None
    zc = float(np.median(inner[:, 2]))
    near = inner[np.abs(inner[:, 2] - zc) < 0.25]     # drop what is behind / in front
    if len(near) < 6:
        return None
    f, l, up = optical_to_base(near[:, 0], near[:, 1], near[:, 2], base_height=base_height)
    fx_, ly_ = float(np.median(f)) - REPORT_X, float(np.median(l))
    rng = math.hypot(fx_, ly_)
    bearing = math.degrees(math.atan2(ly_, fx_))
    wide = box_points(box, color, depth_m, dcam, pad=pad)
    wide = wide[np.abs(wide[:, 2] - zc) < 0.4]
    face = None
    flat = None
    if len(wide) >= 12:
        wf, wl, wu = optical_to_base(wide[:, 0], wide[:, 1], wide[:, 2],
                                     base_height=base_height)
        keep = (wu > 0.03) & (wu < 0.75)               # the wall boards, not the floor
        fit = wall_facing(wf[keep], wl[keep])
        if fit is not None:
            face, rms = fit
            flat = rms < 0.04
    if face is None or not flat:
        face_deg = bearing + 180.0
    else:
        face_deg = math.degrees(face)
    face_deg = (face_deg + 180.0) % 360.0 - 180.0
    return dict(range=round(rng, 2), bearing_deg=round(bearing, 1),
                face_deg=round(face_deg, 1), top=round(float(np.percentile(up, 95)), 2),
                flat=flat)


def locate_without_depth(box, color, size_m, base_height=0.30):
    """Rough range/bearing from a known panel size (a 12 cm QR code, ...) when there is no depth
    reading: square on assumed."""
    u1, v1, u2, v2 = box
    px = max(u2 - u1, v2 - v1)
    if px < 4:
        return None
    z = color.fx * size_m / px
    rx, ry = color.ray((u1 + u2) / 2, (v1 + v2) / 2)
    f, l, up = optical_to_base(rx * z, ry * z, z, base_height=base_height)
    f -= REPORT_X
    b = math.degrees(math.atan2(l, f))
    return dict(range=round(math.hypot(f, l), 2), bearing_deg=round(b, 1),
                face_deg=round((b + 360.0) % 360.0 - 180.0, 1), top=round(float(up), 2),
                flat=None)


# ---------------------------------------------------------------------------- detectors


def decode_qr(img, detectors=None):
    """[(text, 4x2 corner points)] for the QR codes in a BGR image ('' text = found, not read).
    Agnes's reader (tools/scene_tests/scene_node6.py): two OpenCV detectors, then a 3x
    upscaled, sharpened retry of codes that were found but not read."""
    import cv2
    dets = detectors or qr_detectors()
    found = []
    for det in dets:
        try:
            ok, texts, pts, _ = det.detectAndDecodeMulti(img)
        except cv2.error:
            continue
        if ok and pts is not None:
            found = [(t or '', p.reshape(-1, 2)) for t, p in zip(texts, pts)]
            if any(t for t, _ in found):
                return found
    out = []
    for t, p in found:
        if t:
            out.append((t, p))
            continue
        x, y, bw, bh = cv2.boundingRect(p.astype(np.float32))
        m = int(0.2 * max(bw, bh))
        roi = img[max(y - m, 0):y + bh + m, max(x - m, 0):x + bw + m]
        if roi.size:
            g = cv2.cvtColor(cv2.resize(roi, None, fx=3, fy=3, interpolation=cv2.INTER_CUBIC),
                             cv2.COLOR_BGR2GRAY)
            g = cv2.addWeighted(g, 1.8, cv2.GaussianBlur(g, (0, 0), 3), -0.8, 0)
            try:
                t, _, _ = dets[0].detectAndDecode(g)
            except cv2.error:
                t = ''
        out.append((t or '', p))
    return out


def qr_box(pts):
    xs, ys = pts[:, 0], pts[:, 1]
    return float(xs.min()), float(ys.min()), float(xs.max()), float(ys.max())


def hazard_signs(img, min_px=18):
    """Yellow warning triangles with a black border (ISO 7010 W-signs: radiation, high voltage,
    biohazard, laser, ...), the M02 hazard symbols. Colour + shape only, a few ms a frame.
    Returns [(u1, v1, u2, v2, score)]; what the symbol means is left to the VLM at the stop."""
    import cv2
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    # sign yellow (H 20-35, strongly saturated); plywood is orange-brown at H 10-20, S 60-150
    mask = cv2.inRange(hsv, (20, 150, 130), (36, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cnts:
        x, y, w, h = cv2.boundingRect(c)
        if w < min_px or h < min_px * 0.7 or w > 0.8 * img.shape[1]:
            continue
        area = cv2.contourArea(c)
        hull = cv2.convexHull(c)
        tri = cv2.approxPolyDP(hull, 0.08 * cv2.arcLength(hull, True), True)
        ha = cv2.contourArea(hull)
        if ha <= 0:
            continue
        # a filled triangle covers half its box; the black symbol inside makes holes
        fill = ha / float(w * h)
        if len(tri) == 3 and 0.35 < fill < 0.7 and 0.6 < w / float(h) < 1.7:
            out.append((x, y, x + w, y + h, round(min(1.0, area / ha + 0.2), 2)))
    return out


# ---------------------------------------------------------------------------- tracking


class ItemTracker:
    """Gives each physical item a stable id across frames: same type within merge_m in the map
    frame (or the same QR text). Items are dicts like the sim's objective_camera sends."""

    PREFIX = {'qr_code': 'QR', 'survivor': 'Survivor', 'hazard': 'Hazard'}

    def __init__(self, merge_m=0.6):
        self.merge_m = merge_m
        self.items = []          # dict(id, type, name, x, y, n, text)
        self.count = {}

    def match(self, typ, x, y, text=''):
        group = 'room' if typ.startswith('room') else typ
        best, bd = None, self.merge_m
        for it in self.items:
            g = 'room' if it['type'].startswith('room') else it['type']
            if g != group:
                continue
            if text and it.get('text') == text:
                return it
            d = math.hypot(it['x'] - x, it['y'] - y)
            if d < bd and not (text and it.get('text') and it['text'] != text):
                best, bd = it, d
        return best

    def update(self, typ, x, y, text=''):
        it = self.match(typ, x, y, text)
        if it is None:
            base = self.PREFIX.get(typ, 'Room' if typ.startswith('room') else typ)
            self.count[base] = self.count.get(base, 0) + 1
            it = dict(id=len(self.items) + 1, type=typ, name=f'{base}-{self.count[base]}',
                      x=x, y=y, n=0, text='')
            self.items.append(it)
        n = min(it['n'], 5)
        it['x'] = (it['x'] * n + x) / (n + 1)
        it['y'] = (it['y'] * n + y) / (n + 1)
        it['n'] += 1
        if text and not it['text']:
            it['text'] = text
            it['name'] = text[:60]           # docs/LOCATION_REPORT.md: the QR text on the robot
        if typ.startswith('room_') and typ != it['type'] and it['n'] < 4:
            it['type'] = typ                 # early room guesses may still change
        return it
