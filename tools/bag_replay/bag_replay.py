#!/usr/bin/env python3
"""Replay an extracted rosbag (.npz from bag_extract.py) through the obstacle detector, offline.

No ROS needed: it runs the same per-cloud steps as obstacle_detector.process() (the pure-numpy
geometry.detect_obstacles, obstacles.yaml classification and the Tracker), at 5 Hz bag time,
with TF interpolated from the bag's /tf at each cloud's own stamp.

  python3 tools/bag_replay/bag_replay.py stairs1.npz --out out/stairs1
  python3 tools/bag_replay/bag_replay.py cells1.npz --out out/cells1 --param max_rough_entry_step=0.22

The primary cloud is made from /camera/depth/image_raw (the bags have no /camera/depth/points),
the secondary is /livox/points, as in config/robot_params.yaml. Writes <out>.txt (per-cloud
candidates and the final tracks), <out>.json and <out>.png (top view).
"""

import argparse
import dataclasses
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..', '..', 'src', 'lite3_obstacle_crossing')
sys.path.insert(0, PKG)

from lite3_obstacle_crossing.geometry import (  # noqa: E402
    DetectorParams, detect_obstacles, estimate_floor_near, quat_to_matrix)
from lite3_obstacle_crossing.obstacle_types import Tracker, load_config  # noqa: E402
from lite3_obstacle_crossing.unexplored import UnexploredTracker  # noqa: E402


def _nlerp(q0, q1, a):
    if np.dot(q0, q1) < 0:
        q1 = -q1
    q = (1 - a) * q0 + a * q1
    return q / np.linalg.norm(q)


class TfBuffer:
    """Edges parent>child with time series; lookups interpolate, never extrapolate."""

    def __init__(self, t, names, v):
        self.edges = {}
        for name in np.unique(names):
            sel = names == name
            order = np.argsort(t[sel])
            self.edges[name] = (t[sel][order], v[sel][order])
        self.parent = {n.split('>')[1]: n.split('>')[0] for n in self.edges}

    def edge(self, name, t):
        ts, vs = self.edges[name]
        # /tf_static (may be repeated in a bag, with stamps from before it started)
        if len(ts) == 1 or np.allclose(vs, vs[0]):
            v = vs[0]
        else:
            if t < ts[0] or t > ts[-1]:
                return None
            i = int(np.searchsorted(ts, t))
            i = min(max(i, 1), len(ts) - 1)
            a = 0.0 if ts[i] == ts[i - 1] else (t - ts[i - 1]) / (ts[i] - ts[i - 1])
            v = np.concatenate([(1 - a) * vs[i - 1][:3] + a * vs[i][:3],
                                _nlerp(vs[i - 1][3:], vs[i][3:], a)])
        T = np.eye(4)
        T[:3, :3] = quat_to_matrix(*v[3:])
        T[:3, 3] = v[:3]
        return T

    def lookup(self, target, source, t):
        """4x4 transform taking points in source to target, or None."""
        T = np.eye(4)
        f = source
        while f != target:
            if f not in self.parent:
                return None
            p = self.parent[f]
            E = self.edge(p + '>' + f, t)
            if E is None:
                return None
            T = E @ T
            f = p
        return T


def standing_odom(tf, d):
    """A bag recorded without the nav stack has no /tf, so no odometry. Stand in for it with the
    dog in one place, turned as the body IMU says (/imu/data orientation, receive time). Only
    right for a dog standing or turning on the spot (staircurtain_1206, 2026-11-21)."""
    if 'base_link' in tf.parent:
        return
    if 'imu_rx' in d and len(d['imu_rx']):
        t, q = d['imu_rx'][::4], d['imu_v'][::4, :4]
        q = q * np.sign(q[:, 3:4] + 1e-12)
        print(f'no odom->base_link in the bag: dog taken as standing in one place, turned by '
              f'the IMU ({len(t)} samples)')
    else:
        t, q = np.array([0.0]), np.array([[0, 0, 0, 1.0]])
        print('no odom->base_link and no IMU in the bag: dog taken as standing still')
    tf.edges['odom>base_link'] = (t, np.c_[np.zeros((len(t), 3)), q])
    tf.parent['base_link'] = 'odom'


def level_correction(tf, d):
    """Rotation (3x3) to put in front of odom so that the IMU's up is odom's z.

    Uses the /imu/data orientation (gravity-referenced, its yaw is ignored): up in base_link is
    R_imu^T z; mapped into odom with odom->base_link at the same stamp it should be z. The mean
    over the whole bag gives one constant correction (FAST-LIO itself does not drift in tilt)."""
    if 'imu_t' not in d or len(d['imu_t']) == 0:
        print('no /imu/data in the npz: odom used as it is')
        return np.eye(3)
    it = d['imu_t']
    if 'imu_rx' in d:
        it = d['imu_rx']                       # bag receive time
    elif abs(it[0] - d['depth_t'][0]) > 30:
        # stamped with the dog's own clock: line the IMU up with the bag start (good enough for
        # a correction averaged over the whole run)
        it = it - it[0] + d['depth_t'][0]
    ups = []
    for t, v in zip(it[::5], d['imu_v'][::5]):
        T = tf.lookup('odom', 'base_link', t)
        if T is None:
            continue
        up_base = quat_to_matrix(*v[:4]).T @ np.array([0.0, 0.0, 1.0])
        ups.append(T[:3, :3] @ up_base)
    if not ups:
        return np.eye(3)
    u = np.mean(ups, axis=0)
    u /= np.linalg.norm(u)
    spread = math.degrees(np.mean([math.acos(min(1.0, float(np.dot(x, u)))) for x in ups]))
    axis = np.cross(u, [0.0, 0.0, 1.0])
    s, c = np.linalg.norm(axis), float(u[2])
    if s < 1e-9:
        return np.eye(3)
    k = axis / s
    Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    Rc = np.eye(3) + s * Kx + (1 - c) * Kx @ Kx
    print(f'level: odom is tilted {math.degrees(math.atan2(s, c)):.1f} deg from gravity '
          f'(up in odom = {np.round(u, 3)}, spread {spread:.1f} deg over {len(ups)} IMU samples)')
    return Rc


def depth_to_points(img, K, stride):
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    v, u = np.nonzero(img)
    z = img[v, u].astype(np.float64) / 1000.0
    u, v = u * stride, v * stride
    return np.column_stack([(u - cx) * z / fx, (v - cy) * z / fy, z])


def sample(pts, n):
    if len(pts) > n:
        pts = pts[np.random.default_rng(0).choice(len(pts), n, replace=False)]
    return pts


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('npz')
    ap.add_argument('--out', required=True, help='output path prefix')
    ap.add_argument('--config', default=os.path.join(PKG, 'config', 'obstacles.yaml'))
    ap.add_argument('--param', action='append', default=[],
                    help='DetectorParams override, name=value (repeatable)')
    ap.add_argument('--no-lidar', action='store_true')
    ap.add_argument('--frame', default='level', choices=['level', 'odom', 'map'],
                    help='global frame: map = the bag\'s map (lab SLAM, corrects in 3D), odom = '
                    'FAST-LIO odom as recorded, level (default) = odom turned so that gravity '
                    '(from /imu/data) is straight down; FAST-LIO keeps the attitude the dog '
                    'started in as level')
    ap.add_argument('--start', type=float, default=0.0, help='s from bag start')
    ap.add_argument('--end', type=float, default=1e9)
    ap.add_argument('--dump', action='store_true',
                    help='also write <out>_timeline.json (tracks every step) and <out>_clouds.npz '
                    '(the floor-relative depth clouds) for tools/bag_replay/preview_video.py')
    a = ap.parse_args()

    # robot_params.yaml values for the real dog
    node = dict(max_range=4.5, classify_range=3.5, secondary_max_range=8.0,
                self_box=(-0.45, 0.45, -0.28, 0.28), primary_view=(3.0, 40.0),
                max_points=60000, cloud_max_age=0.5, period=0.2, confirm_count=5, alpha=0.3)
    params = DetectorParams(max_entry_step=0.16, max_rough_entry_step=0.16, min_entry_width=0.50)
    for kv in a.param:
        k, v = kv.split('=')
        params = dataclasses.replace(params, **{k: type(getattr(params, k))(float(v))})
    config = load_config(a.config)

    with np.load(a.npz) as z:
        d = {key: z[key] for key in z.files}   # an NpzFile decompresses on every access
    tf = TfBuffer(d['tf_t'], d['tf_names'], d['tf_v'])
    standing_odom(tf, d)
    K = d['K']
    stride = int(d['stride']) if 'stride' in d else 2
    dframe = str(d['depth_frame']) if 'depth_frame' in d else 'camera_depth_optical_frame'
    lframe = str(d['lidar_frame']) if 'lidar_frame' in d else 'livox_frame'
    C = np.eye(4)
    base = 'map' if a.frame == 'map' else 'odom'
    if a.frame == 'level':
        C[:3, :3] = level_correction(tf, d)
    lid_off = np.concatenate([[0], np.cumsum(d['lidar_n'])])
    t0 = min(list(d['depth_t'][:1]) + list(d['lidar_t'][:1]))   # LiDAR-only bags have no depth
    msgs = [(t, 'depth', i) for i, t in enumerate(d['depth_t'])]
    if not a.no_lidar:
        msgs += [(t, 'lidar', i) for i, t in enumerate(d['lidar_t'])]
    msgs.sort()
    topics = ['depth'] + ([] if a.no_lidar else ['lidar'])

    tracker = Tracker(alpha=node['alpha'], confirm_count=node['confirm_count'])
    unexplored = UnexploredTracker()
    log, path, track_hist, timeline = [], [], [], []
    latest = {}
    k = 0
    now = t0 + a.start
    t_end = min(msgs[-1][0], t0 + a.end) + node['period']
    cloud_cache = {}
    while now < t_end:
        while k < len(msgs) and msgs[k][0] <= now:
            t, topic, i = msgs[k]
            if t >= t0 + a.start:
                latest[topic] = (t, i)
            k += 1
        fresh = [(tp, ti) for tp, ti in latest.items() if now - ti[0] < node['cloud_max_age']]
        received = dict(latest)
        latest = {}
        fresh.sort(key=lambda x: topics.index(x[0]))
        floor = float('nan')
        for topic, (stamp, i) in fresh:
            # LiDAR-only bag: the LiDAR is the primary cloud, as on the dog with camera:=false
            primary = topic == 'depth' or len(d['depth_t']) == 0
            frame = dframe if topic == 'depth' else lframe
            T = tf.lookup(base, frame, stamp)
            R = tf.lookup(base, 'base_link', stamp)
            if T is None or R is None:
                latest.setdefault(topic, received[topic])
                continue
            T, R = C @ T, C @ R
            n = max(1000, node['max_points'] // len(topics))
            if topic == 'depth':
                raw = depth_to_points(d['depth'][i], K, stride)
            else:
                raw = d['lidar'][lid_off[i]:lid_off[i + 1]].astype(np.float64)
                raw = raw[np.all(np.isfinite(raw), axis=1) & (np.linalg.norm(raw, axis=1) > 0.05)]
            raw = sample(raw, n)
            if len(raw) == 0:
                continue
            pts = raw @ T[:3, :3].T + T[:3, 3]
            sensor_xy = T[:2, 3]
            robot_xy = R[:2, 3]
            Rq = R[:3, :3]
            robot_yaw = math.atan2(Rq[1, 0], Rq[0, 0])
            roll = math.degrees(math.atan2(Rq[2, 1], Rq[2, 2]))
            pitch = math.degrees(-math.asin(max(-1, min(1, Rq[2, 0]))))
            if primary:
                path.append((stamp - t0, robot_xy[0], robot_xy[1], robot_yaw, R[2, 3], roll, pitch))
            dx, dy = pts[:, 0] - robot_xy[0], pts[:, 1] - robot_xy[1]
            keep = np.hypot(dx, dy) < (node['max_range'] if primary else node['secondary_max_range'])
            c, s = math.cos(robot_yaw), math.sin(robot_yaw)
            u, v = c * dx + s * dy, -s * dx + c * dy
            bx0, bx1, by0, by1 = node['self_box']
            keep &= ~((u > bx0) & (u < bx1) & (v > by0) & (v < by1))
            pts = pts[keep]
            p = params
            if primary and math.isnan(p.fixed_floor_z):
                fz_near = estimate_floor_near(u[keep], v[keep], pts[:, 2], p)
                if not math.isnan(fz_near):
                    p = dataclasses.replace(p, fixed_floor_z=fz_near)
            if not primary and not math.isnan(floor):
                p = dataclasses.replace(p, fixed_floor_z=floor)
            rejected = []
            fz, cands = detect_obstacles(pts, sensor_xy, p, rejected)
            if primary:
                floor = fz
                cloud_cache[i] = pts - np.array([0.0, 0.0, fz])   # z = height above floor
            unexplored.update(rejected, now, 0.0 if primary else 0.30)
            if primary:
                dists = [float(np.hypot(*(cd.entry_xy - sensor_xy))) for cd in cands]
                types = [config.classify(cd, None, dist) if dist < node['classify_range']
                         else None for cd, dist in zip(cands, dists)]
            else:
                rng, half = node['primary_view']

                def in_view(xy):
                    ddx, ddy = xy[0] - robot_xy[0], xy[1] - robot_xy[1]
                    if math.hypot(ddx, ddy) > rng:
                        return False
                    b = math.atan2(ddy, ddx) - robot_yaw
                    return abs(math.atan2(math.sin(b), math.cos(b))) < math.radians(half)
                cands = [cd for cd in cands if not in_view(cd.entry_xy)]
                types = [None] * len(cands)
            tracker.update(cands, types, now)
            for cd, ty in zip(cands, types):
                log.append(dict(
                    t=round(stamp - t0, 2), src=topic, type=ty, floor=round(fz, 3),
                    x=round(float(cd.entry_xy[0]), 3), y=round(float(cd.entry_xy[1]), 3),
                    yaw=round(math.degrees(cd.yaw)), step=round(cd.entry_step_height, 3),
                    width=round(cd.face_width, 2), entry_w=round(cd.entry_width, 2),
                    depth=round(cd.depth, 2), maxh=round(cd.max_height, 2),
                    inner=round(cd.inner_height, 3), rough=round(cd.edge_roughness, 3),
                    steps=cd.edge_steps, clear=round(cd.clearance, 2),
                    fill=round(getattr(cd, 'fill', 0.0), 2),
                    spread=round(getattr(cd, 'top_spread', 0.0), 3),
                    holes=round(getattr(cd, 'holes', 0.0), 2),
                    dist=round(float(np.hypot(*(cd.entry_xy - robot_xy))), 2),
                    robot=[round(float(robot_xy[0]), 2), round(float(robot_xy[1]), 2),
                           round(math.degrees(robot_yaw))]))
        track_hist.append((now - t0, [(t.id, t.type, tracker.confirmed(t)) for t in tracker.tracks]))
        if a.dump:
            timeline.append(dict(t=round(now - t0, 2), tracks=[
                dict(id=t.id, type=t.type, confirmed=tracker.confirmed(t), x=round(float(t.x), 3),
                     y=round(float(t.y), 3), yaw=round(math.degrees(t.yaw)),
                     crossed=bool(getattr(t, 'crossed', False))) for t in tracker.tracks]))
        now += node['period']

    tracks = []
    for t in tracker.tracks:
        first_conf = next((h[0] for h in track_hist if any(i == t.id and cf for i, _, cf in h[1])),
                          None)
        ty = config.type_by_name(t.type)
        gait = ty.segments[0].gait if ty and ty.segments else next(
            (g for m, g in config.generic_by_step if t.entry_step_height <= m), None)
        tracks.append(dict(
            id=t.id, type=t.type, gait=gait, confirmed=tracker.confirmed(t),
            confirmed_at=first_conf, obs=t.observations, votes=t.type_votes,
            x=round(t.x, 3), y=round(t.y, 3), yaw=round(math.degrees(t.yaw)),
            step=round(t.entry_step_height, 3), width=round(t.face_width, 2),
            entry_w=round(t.entry_width, 2), depth=round(t.depth, 2),
            maxh=round(t.max_height, 2), inner=round(t.inner_height, 3),
            first_seen=round(t.first_seen - t0, 1), last_seen=round(t.last_seen - t0, 1)))
    unx = [dict(id=u['id'], x=round(float(u['center'][0]), 2), y=round(float(u['center'][1]), 2),
                size=[round(2 * float(h), 2) for h in u['half']], maxh=round(u['max_height'], 2),
                obs=u['observations']) for u in unexplored.tracks if unexplored.confirmed(u)]
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out + '.json', 'w') as f:
        json.dump(dict(params=dataclasses.asdict(params), tracks=tracks, unexplored=unx,
                       candidates=log, path=path), f, indent=1, default=float)
    with open(a.out + '.txt', 'w') as f:
        f.write(f'frame {a.frame}, params {a.param}\n')
        f.write(f'{a.npz}: {len(path)} depth clouds processed, {len(log)} candidates\n\n')
        f.write('FINAL TRACKS (map frame; x,y = entry spot on the face, yaw = crossing direction)\n')
        for t in tracks:
            f.write(json.dumps(t) + '\n')
        f.write('\nUNEXPLORED (confirmed)\n')
        for u in unx:
            f.write(json.dumps(u) + '\n')
        f.write('\nPATH (t, x, y, yaw deg, z, roll, pitch) every 2 s\n')
        last = -9
        for p in path:
            if p[0] - last >= 2:
                f.write(f'{p[0]:6.1f} {p[1]:6.2f} {p[2]:6.2f} {math.degrees(p[3]):5.0f} '
                        f'{p[4]:5.2f} {p[5]:5.1f} {p[6]:5.1f}\n')
                last = p[0]
        f.write('\nCANDIDATES\n')
        for c in log:
            f.write(json.dumps(c) + '\n')
    if a.dump:
        with open(a.out + '_timeline.json', 'w') as f:
            json.dump(timeline, f)
        keys = sorted(cloud_cache)
        np.savez_compressed(a.out + '_clouds.npz',
                            t=np.repeat([d['depth_t'][k] - t0 for k in keys],
                                        [len(cloud_cache[k][::8]) for k in keys]),
                            pts=np.concatenate([cloud_cache[k][::8] for k in keys]).astype(np.float32)
                            if keys else np.zeros((0, 3), np.float32))
    plot(a.out + '.png', d, cloud_cache, path, tracks, log, unx, a.frame)
    for t in tracks:
        print(json.dumps(t))
    print('unexplored:', len(unx))


def plot(png, d, clouds, path, tracks, log, unx, frame):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, ax = plt.subplots(figsize=(10, 9))
    if clouds:
        keys = sorted(clouds)[::max(1, len(clouds) // 60)]
        pts = np.concatenate([clouds[k][::4] for k in keys])
        h = pts[:, 2]
        sel = (h > -0.15) & (h < 0.7)
        sc = ax.scatter(pts[sel, 0], pts[sel, 1], c=h[sel], s=0.3, cmap='viridis', vmin=-0.05,
                        vmax=0.45)
        fig.colorbar(sc, ax=ax, label='height above the floor under the dog (m)')
    pa = np.array(path)
    if len(pa):
        ax.plot(pa[:, 1], pa[:, 2], 'k-', lw=1, label='base_link path')
        ax.plot(pa[0, 1], pa[0, 2], 'ko')
    colours = {'stairs': 'red', 'terrain_blocks': 'orange', 'terrain_cell': 'magenta',
               'course_step': 'blue',
               'terrain_triangles': 'brown', 'curtain': 'cyan', 'unknown': 'grey'}
    for c in log:
        if c['src'] == 'depth' and c['type']:
            ax.plot(c['x'], c['y'], '.', ms=3, color=colours.get(c['type'], 'grey'), alpha=0.5)
    for t in tracks:
        col = colours.get(t['type'], 'grey')
        yaw = math.radians(t['yaw'])
        ax.arrow(t['x'], t['y'], 0.3 * math.cos(yaw), 0.3 * math.sin(yaw), width=0.02, color=col)
        ax.annotate(f"#{t['id']} {t['type']}{'' if t['confirmed'] else '?'}\n{t['gait']}, step "
                    f"{t['step']:.2f}", (t['x'], t['y']), fontsize=8, color=col,
                    xytext=(5, -18), textcoords='offset points')
    for u in unx:
        ax.plot(u['x'], u['y'], 'x', color='black')
    ax.set_aspect('equal')
    ax.set_xlabel(f'x (m), frame {frame}')
    ax.set_ylabel(f'y (m), frame {frame}')
    ax.set_title(os.path.basename(png)[:-4] + ': tracks (arrows = entry spot + direction), '
                 'x = unexplored clusters')
    ax.legend(loc='best', fontsize=8)
    fig.tight_layout()
    fig.savefig(png, dpi=110)


if __name__ == '__main__':
    main()
