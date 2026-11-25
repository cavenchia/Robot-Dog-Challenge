"""obstacle_photo: name the next obstacle from ONE photo taken standing still (no ROS at import).

The dog stops in the middle of a cell, takes a few colour frames over about 2 s (one compressed
colour subscription, opened for the moment and closed again: no depth topic, no constant
stream), keeps the sharpest, and compares it with the reference photos in a folder on the dog.

Reference folder (photo_dir), either of these:
    photo_dir/step/anything.jpg        one subfolder per obstacle type, any number of photos
    photo_dir/block/anything.jpg
or
    photo_dir/step_1.jpg               one flat folder, type = the name before the first "_"
    photo_dir/block_1.jpg
The type names are yours ('step', 'block', ...). The references must be taken by the dog's own
camera from the same pose it will photograph from (middle of a 10 cm cell, facing the exit), on
both floor colours.

How it compares: ORB features (OpenCV, no network, no GPU, well under a second on the dog) with
a ratio test, then a RANSAC homography; a type's score is its best reference's number of inliers.
The answer is the best type only when it has at least `min_inliers` AND beats the runner-up by
`margin`; otherwise it is None ("unknown": the caller falls back to the safe default).
"""

import glob
import math
import os
import time
from dataclasses import dataclass, field

import numpy as np

EXTS = ('.jpg', '.jpeg', '.png', '.bmp')


@dataclass
class PhotoParams:
    width: int = 640            # photos are scaled to this width before matching
    nfeatures: int = 1000
    ratio: float = 0.75         # Lowe's ratio test
    min_good: int = 8           # good matches needed before a homography is tried
    min_inliers: int = 12       # a type needs at least this many RANSAC inliers
    margin: float = 1.5         # and this many times the runner-up's
    ransac_px: float = 5.0


@dataclass
class Identified:
    kind: object                # the type name, or None (unknown)
    scores: dict                # type -> inliers
    frame: int                  # index of the (sharpest) frame used
    why: str = ''


def _cv2():
    import cv2
    return cv2


def _prepare(img, p):
    """Grey, scaled to p.width."""
    cv2 = _cv2()
    g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    h, w = g.shape[:2]
    if w != p.width:
        g = cv2.resize(g, (p.width, max(1, int(round(h * p.width / w)))))
    return g


def _features(img, p):
    cv2 = _cv2()
    orb = cv2.ORB_create(nfeatures=p.nfeatures)
    kp, des = orb.detectAndCompute(_prepare(img, p), None)
    pts = np.float32([k.pt for k in kp]) if kp else np.zeros((0, 2), np.float32)
    return pts, des


def sharpness(img):
    """Variance of the Laplacian: higher is sharper."""
    cv2 = _cv2()
    g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(g, cv2.CV_64F).var())


@dataclass
class References:
    kinds: dict = field(default_factory=dict)       # type -> [(points, descriptors, name)]

    def __bool__(self):
        return any(self.kinds.values())

    def names(self):
        return {k: len(v) for k, v in self.kinds.items()}


def load_references(folder, p=None):
    """Read every reference photo under `folder` (layouts in the module docstring)."""
    p = p or PhotoParams()
    cv2 = _cv2()
    folder = os.path.expanduser(folder)
    refs = References()
    files = []
    for path in sorted(glob.glob(os.path.join(folder, '**', '*'), recursive=True)):
        if os.path.isfile(path) and path.lower().endswith(EXTS):
            rel = os.path.relpath(path, folder)
            parts = rel.split(os.sep)
            kind = parts[0] if len(parts) > 1 else os.path.splitext(parts[0])[0].split('_')[0]
            files.append((kind, path))
    for kind, path in files:
        img = cv2.imread(path)
        if img is None:
            continue
        pts, des = _features(img, p)
        if des is None or len(pts) < p.min_good:
            continue
        refs.kinds.setdefault(kind, []).append((pts, des, os.path.basename(path)))
    return refs


def _inliers(pts_a, des_a, pts_b, des_b, p):
    """RANSAC inliers of the best homography from photo A onto reference B (0 if none)."""
    cv2 = _cv2()
    if des_a is None or des_b is None or len(des_a) < 2 or len(des_b) < 2:
        return 0
    bf = cv2.BFMatcher(cv2.NORM_HAMMING)
    good = []
    for pair in bf.knnMatch(des_a, des_b, k=2):
        if len(pair) == 2 and pair[0].distance < p.ratio * pair[1].distance:
            good.append(pair[0])
    if len(good) < p.min_good:
        return 0
    src = np.float32([pts_a[m.queryIdx] for m in good]).reshape(-1, 1, 2)
    dst = np.float32([pts_b[m.trainIdx] for m in good]).reshape(-1, 1, 2)
    H, mask = cv2.findHomography(src, dst, cv2.RANSAC, p.ransac_px)
    return 0 if H is None else int(mask.sum())


def identify(frames, refs, p=None):
    """Name the obstacle in the sharpest of `frames` (BGR arrays) from `refs`."""
    p = p or PhotoParams()
    if not frames:
        return Identified(None, {}, -1, 'no photo')
    if not refs:
        return Identified(None, {}, -1, 'no reference photos')
    best = max(range(len(frames)), key=lambda i: sharpness(frames[i]))
    pts, des = _features(frames[best], p)
    scores = {kind: max((_inliers(pts, des, rp, rd, p) for rp, rd, _ in lst), default=0)
              for kind, lst in refs.kinds.items()}
    ranked = sorted(scores.items(), key=lambda kv: -kv[1])
    top = ranked[0]
    second = ranked[1][1] if len(ranked) > 1 else 0
    if top[1] < p.min_inliers:
        return Identified(None, scores, best, f'weak match ({top[1]} < {p.min_inliers})')
    if top[1] < p.margin * second:
        return Identified(None, scores, best,
                          f'{top[0]} {top[1]} too close to the runner-up {second}')
    return Identified(top[0], scores, best)


def save_log(folder, frames, result, tag=''):
    """Keep the photo used and what it scored, to look at afterwards. Never raises."""
    try:
        cv2 = _cv2()
        folder = os.path.expanduser(folder)
        os.makedirs(folder, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        name = f'{stamp}_{tag}_{result.kind or "unknown"}'
        if 0 <= result.frame < len(frames):
            cv2.imwrite(os.path.join(folder, name + '.jpg'), frames[result.frame])
        with open(os.path.join(folder, name + '.txt'), 'w') as f:
            f.write(f'kind={result.kind}\nscores={result.scores}\nwhy={result.why}\n')
    except Exception:
        pass


def grab_frames(cm, topic, count=3, span=2.0, timeout=5.0, callback_group=None):
    """A few colour frames over `span` s from a compressed (or raw) image topic: open one
    subscription on the crossing manager node, collect, close it. [] if nothing arrives."""
    cv2 = _cv2()
    from sensor_msgs.msg import CompressedImage, Image
    got = []

    def decode(m):
        if hasattr(m, 'format'):
            return cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
        buf = np.frombuffer(bytes(m.data), np.uint8)
        if m.encoding in ('bgr8', 'rgb8'):
            img = buf.reshape(m.height, m.width, 3)
            return img[:, :, ::-1].copy() if m.encoding == 'rgb8' else img.copy()
        return None

    def on_image(m):
        got.append((time.monotonic(), m))

    kw = {'callback_group': callback_group} if callback_group is not None else {}
    sub = cm.create_subscription(
        CompressedImage if topic.endswith('compressed') else Image, topic, on_image, 1, **kw)
    frames, t0, last = [], time.monotonic(), -1e9
    try:
        gap = span / max(count, 1)
        while len(frames) < count and time.monotonic() - t0 < max(span, timeout):
            if got and got[-1][0] - last >= gap * 0.9:
                last = got[-1][0]
                img = decode(got[-1][1])
                if img is not None:
                    frames.append(img)
            time.sleep(0.05)
    finally:
        cm.destroy_subscription(sub)
    return frames
