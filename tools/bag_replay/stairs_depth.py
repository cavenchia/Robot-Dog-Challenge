#!/usr/bin/env python3
"""What the depth camera sees of the stairs: offline check on a bag (real dog or sim).

  source /opt/ros/humble/setup.bash
  python3 tools/bag_replay/stairs_depth.py <bag dir> <stairs x> <stairs y> [--topic /lite3_nav/relay/camera]

For every depth cloud whose camera is within 1.6 m of the stairs point and looking at it, prints:
  - the height profile straight ahead (|y| < 0.30 m in the camera's heading frame), 5 cm bins
  - the first raised bin: distance from the camera and height (the first step)
  - the raised width just past the first step: left/right edge and the centre offset (squareness)
  - the distinct height levels (treads every ~15-20 cm = stairs; one level = a flat-topped box)
The stairs point is any point on the stairs (e.g. the stairs track's position from the log).
Needs only the bag: /tf, /tf_static and the depth cloud topic (camera:=true for every frame,
depth_snapshot:=true for cell stops only).
"""
import argparse
import bisect
import math

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage


def rot(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def mat(tr, q):
    m = np.eye(4)
    m[:3, :3] = rot(q)
    m[:3, 3] = tr
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('sx', type=float)
    ap.add_argument('sy', type=float)
    ap.add_argument('--topic', default='/lite3_nav/relay/camera')
    ap.add_argument('--max-frames', type=int, default=20)
    a = ap.parse_args()

    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/tf_static', a.topic]))
    tf, clouds, t0 = {}, [], None
    while r.has_next():
        tp, d, t = r.read_next()
        t0 = t0 or t
        if tp == a.topic:
            clouds.append(((t - t0) / 1e9, deserialize_message(d, PointCloud2)))
            continue
        for ts in deserialize_message(d, TFMessage).transforms:
            k = ts.header.frame_id + '>' + ts.child_frame_id
            st = ts.header.stamp.sec + ts.header.stamp.nanosec * 1e-9
            tr, q = ts.transform.translation, ts.transform.rotation
            lst = tf.setdefault(k, ([], []))
            lst[0].append(st if tp == '/tf' else 0.0)
            lst[1].append(mat([tr.x, tr.y, tr.z], [q.x, q.y, q.z, q.w]))

    def look(k, st):
        ts, ms = tf[k]
        return ms[min(bisect.bisect_left(ts, st), len(ts) - 1)]

    def to_map(frame, st):
        m, cur = np.eye(4), frame
        for _ in range(10):
            par = [k for k in tf if k.endswith('>' + cur)]
            if not par:
                break
            m = look(par[0], st) @ m
            cur = par[0].split('>')[0]
            if cur == 'map':
                break
        return m

    print(f'{len(clouds)} depth clouds on {a.topic}')
    shown = 0
    for s, msg in clouds:
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        m = to_map(msg.header.frame_id, st)
        cam = m[:3, 3]
        # camera heading: its optical z axis projected on the floor
        fwd = m[:3, 2]
        yaw = math.atan2(fwd[1], fwd[0])
        bearing = math.atan2(a.sy - cam[1], a.sx - cam[0])
        dist = math.hypot(a.sx - cam[0], a.sy - cam[1])
        off = abs((bearing - yaw + math.pi) % (2 * math.pi) - math.pi)
        if dist > 1.6 or off > math.radians(35):
            continue
        offs = {f.name: f.offset for f in msg.fields}
        raw = np.frombuffer(bytes(msg.data), np.uint8).reshape(-1, msg.point_step)
        xyz = np.stack([raw[:, offs[c]:offs[c] + 4].copy().view(np.float32)[:, 0] for c in 'xyz'], 1)
        xyz = xyz[np.isfinite(xyz).all(1)]
        w = xyz @ m[:3, :3].T + m[:3, 3]
        # heading frame: x ahead along the camera's yaw, y to its left
        c, sn = math.cos(yaw), math.sin(yaw)
        dx, dy = w[:, 0] - cam[0], w[:, 1] - cam[1]
        x, y = c * dx + sn * dy, -sn * dx + c * dy
        near = (x > 0.1) & (x < 2.0) & (np.abs(y) < 1.0)
        if near.sum() < 200:
            continue
        floor = np.percentile(w[near, 2], 3)
        z = w[:, 2] - floor
        print(f'\n== t {s:6.1f} s  camera ({cam[0]:.2f},{cam[1]:.2f}) heading {math.degrees(yaw):+.0f} deg, '
              f'stairs point {dist:.2f} m at {math.degrees(off):.0f} deg off the heading, {near.sum()} pts')
        strip = near & (np.abs(y) < 0.30)
        bins = np.arange(0.2, 1.81, 0.05)
        prof = []
        for lo, hi in zip(bins[:-1], bins[1:]):
            sel = strip & (x >= lo) & (x < hi)
            prof.append(np.percentile(z[sel], 90) if sel.sum() >= 5 else np.nan)
        prof = np.array(prof)
        print('  ahead (m):  ' + ' '.join(f'{b:.2f}' for b in bins[:-1:2]))
        print('  height (m): ' + ' '.join('  -  ' if np.isnan(h) else f'{h:5.2f}' for h in prof[::2]))
        up = np.where(~np.isnan(prof) & (prof > 0.08))[0]
        if not len(up):
            print('  nothing raised straight ahead')
        else:
            x0 = bins[up[0]]
            print(f'  first step: {x0:.2f} m ahead, {prof[up[0]]:.2f} m high')
            # tread band only (sim check 26 Nov: with walls included the width was the 1.01 m
            # corridor, not the 0.80 m stairs): points at the first step's height, not wall height
            h0 = prof[up[0]]
            # plateaus in the profile (sim check: counting height-histogram levels did not
            # separate box 16 / wall 15 / stairs 7): runs of 2+ bins within 3 cm of each other,
            # only up to first step + 0.5 m and stopping at the first one over 0.35 m (sim v2:
            # at +-10 deg the strip ran past the stairs' top into the end wall)
            plats, run = [], []
            end = np.searchsorted(bins, x0 + 0.5)
            for h in prof[up[0]:end]:
                if np.isnan(h):
                    continue
                if run and abs(h - np.mean(run)) > 0.03:
                    if len(run) >= 2:
                        plats.append(round(float(np.mean(run)), 2))
                    run = []
                run.append(h)
            if len(run) >= 2:
                plats.append(round(float(np.mean(run)), 2))
            for i, p in enumerate(plats):
                if p > 0.35:
                    plats = plats[:i + 1]
                    break
            # width/centre on the SECOND tread's height band when there is one (sim v2: the
            # first tread's band also caught the 10 cm course base, so the width was the
            # 1.01 m corridor, not the 0.80 m stairs)
            band = (plats[1] if len(plats) > 1 and plats[1] <= 0.35 else h0)
            sel = near & (x > x0) & (x < x0 + 0.6) & (np.abs(z - band) < 0.04) & (np.abs(y) < 0.7)
            if sel.sum() > 20:
                yl, yr = np.percentile(y[sel], 97), np.percentile(y[sel], 3)
                print(f'  tread at {band:.2f} m: left {yl:+.2f} m, right {yr:+.2f} m -> width '
                      f'{yl - yr:.2f} m, centre {(yl + yr) / 2:+.2f} m off the heading line')
            # yaw to the stairs from the first step's front edge: per 5 cm of y, the nearest x
            # where the floor rises; a line through those (sim v2: the centre offset
            # under-read +-10 deg as -+0.06 m)
            face = near & (z > 0.06) & (z < h0 + 0.04) & (x > x0 - 0.1) & (x < x0 + 0.3) & (np.abs(y) < 0.5)
            ys, xs = [], []
            for yb in np.arange(-0.5, 0.5, 0.05):
                m2 = face & (y >= yb) & (y < yb + 0.05)
                if m2.sum() >= 3:
                    ys.append(yb + 0.025)
                    xs.append(np.percentile(x[m2], 5))
            if len(ys) >= 5:
                k = np.polyfit(ys, xs, 1)[0]
                print(f'  first step edge: {math.degrees(math.atan(-k)):+.1f} deg off square '
                      f'({len(ys)} slices)')
            rising = all(b > a for a, b in zip(plats, plats[1:]))
            steps_ok = h0 <= 0.25 and len(plats) >= 2 and rising
            print(f'  plateaus ahead: {plats} -> '
                  + ('stairs-like (low first step, rising treads)' if steps_ok else
                     'box/wall-like (tall first face)' if h0 > 0.35 else 'unclear'))
        shown += 1
        if shown >= a.max_frames:
            break
    if not shown:
        print('no depth cloud looks at that point from within 1.6 m')


if __name__ == '__main__':
    main()
