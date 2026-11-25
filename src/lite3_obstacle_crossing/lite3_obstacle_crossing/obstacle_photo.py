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


class Detector:
    """The whole detector behind one call, so it can be tested without any movement code:

        det = Detector('/home/user/obstacle_pictures')
        result = det.detect(node)                  # takes the photo, compares, answers
        result = det.detect(frames=[cv2.imread('a.jpg')])    # or from photos you give it

    `result` is an Identified (kind, scores, frame, why). The movement code only calls this."""

    def __init__(self, photo_dir, topic='/camera/color/image_raw/compressed', frames=3,
                 span=2.0, params=None, log_dir=''):
        self.photo_dir, self.topic = photo_dir, topic
        self.count, self.span = frames, span
        self.params = params or PhotoParams()
        self.log_dir = log_dir
        self._refs = None

    @property
    def refs(self):
        if self._refs is None:
            self._refs = load_references(self.photo_dir, self.params)
        return self._refs

    def detect(self, node=None, frames=None, tag='', callback_group=None):
        """Photo (from `frames`, or from the camera through `node`) -> Identified. Never raises:
        a camera or OpenCV problem comes back as kind None with the reason in `why`."""
        try:
            if not self.refs:
                return Identified(None, {}, -1, f'no reference photos in {self.photo_dir}')
            if frames is None:
                if node is None:
                    return Identified(None, {}, -1, 'no node to take a photo with')
                frames = grab_frames(node, self.topic, self.count, self.span,
                                     callback_group=callback_group)
            result = identify(frames, self.refs, self.params)
        except Exception as e:
            return Identified(None, {}, -1, f'detector failed: {e}')
        if self.log_dir:
            save_log(self.log_dir, frames, result, tag=tag)
        return result


def evaluate(det, folder):
    """Accuracy on a folder of test photos laid out as folder/<true type>/*.jpg (photos NOT in the
    reference folder). Returns (right, total, rows) with a row (true, said, scores, file) each."""
    cv2 = _cv2()
    rows = []
    folder = os.path.expanduser(folder)
    for path in sorted(glob.glob(os.path.join(folder, '*', '*'))):
        if not path.lower().endswith(EXTS):
            continue
        img = cv2.imread(path)
        if img is None:
            continue
        res = det.detect(frames=[img])
        rows.append((os.path.basename(os.path.dirname(path)), res.kind, res.scores,
                     os.path.basename(path)))
    return sum(1 for t, k, _, _ in rows if t == k), len(rows), rows


def watch(det, node, every=2.0, on_enter=False, tag='watch', out=print, sleep=time.sleep,
          read=input, count=None):
    """Drive the dog yourself; this just reports what it sees. Every `every` s (or each time you
    press Enter when `on_enter`) it takes a photo and prints the answer, one line each:
        12:03:41  blocks      (blocks 63, wall_wood 9)
        12:03:44  unknown     (weak match (7 < 12))
    `count` stops after that many answers (for tests); otherwise Ctrl-C ends it."""
    n = 0
    while count is None or n < count:
        if on_enter:
            read('Enter = photo (Ctrl-C to stop) ')
        r = det.detect(node, tag=tag)
        top = sorted(r.scores.items(), key=lambda kv: -kv[1])[:2]
        detail = ', '.join(f'{k} {v}' for k, v in top) if top else r.why
        if r.kind is None and top:
            detail = f'{r.why}; {detail}'
        out(f'{time.strftime("%H:%M:%S")}  {(r.kind or "unknown"):<10}  ({detail})')
        n += 1
        if not on_enter and (count is None or n < count):
            sleep(every)
    return n


def main(argv=None):
    """Test the detector on its own:

      python3 -m lite3_obstacle_crossing.obstacle_photo --refs DIR --image a.jpg b.jpg
      python3 -m lite3_obstacle_crossing.obstacle_photo --refs DIR --check TESTDIR
      python3 -m lite3_obstacle_crossing.obstacle_photo --refs DIR --camera     (on the dog, ROS)
      python3 -m lite3_obstacle_crossing.obstacle_photo --refs DIR --watch      (drive by hand)
      python3 -m lite3_obstacle_crossing.obstacle_photo --refs DIR --watch --enter   (photo on Enter)
    """
    import argparse
    ap = argparse.ArgumentParser(description=main.__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--refs', required=True, help='the reference photo folder')
    ap.add_argument('--image', nargs='*', help='photo files to identify')
    ap.add_argument('--check', help='folder of test photos, one subfolder per true type')
    ap.add_argument('--camera', action='store_true', help='take a photo with the camera')
    ap.add_argument('--watch', action='store_true',
                    help='keep reporting the obstacle in front, every --every s (drive by hand)')
    ap.add_argument('--every', type=float, default=2.0, help='seconds between photos in --watch')
    ap.add_argument('--enter', action='store_true', help='with --watch: photo only on Enter')
    ap.add_argument('--topic', default='/camera/color/image_raw/compressed')
    ap.add_argument('--log', default='', help='save the photo and scores here')
    a = ap.parse_args(argv)
    det = Detector(a.refs, topic=a.topic, log_dir=a.log)
    print('references:', det.refs.names() or 'none found')
    if a.image:
        cv2 = _cv2()
        for path in a.image:
            img = cv2.imread(path)
            r = Identified(None, {}, -1, 'cannot read the file') if img is None \
                else det.detect(frames=[img], tag='file')
            print(f'{path}: {r.kind or "unknown"}  scores {r.scores}  {r.why}')
    if a.check:
        right, total, rows = evaluate(det, a.check)
        for true, said, scores, name in rows:
            print(f'{"ok " if true == said else "BAD"} {true}/{name}: said {said or "unknown"} '
                  f'{scores}')
        print(f'{right}/{total} right')
    if a.camera or a.watch:
        import threading
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        rclpy.init()
        node = rclpy.create_node('obstacle_photo_test')
        ex = SingleThreadedExecutor()
        ex.add_node(node)
        threading.Thread(target=ex.spin, daemon=True).start()
        try:
            if a.watch:
                watch(det, node, a.every, a.enter)
            else:
                r = det.detect(node, tag='camera')
                print(f'camera: {r.kind or "unknown"}  scores {r.scores}  {r.why}')
        except KeyboardInterrupt:
            print('stopped')
        finally:
            rclpy.shutdown()


if __name__ == '__main__':
    main()
