#!/usr/bin/env python3
"""Find rooms in an extracted bag (.npz from bag_extract.py) with lite3_obstacle_crossing/rooms.py.

  python3 tools/bag_replay/bag_extract.py ~/dog_2026-11-21/maze_1132/maze_1132_0.db3 maze.npz \\
      --lidar-topic /lite3_nav/relay/livox
  python3 tools/bag_replay/rooms_replay.py maze.npz --end 95

All LiDAR clouds up to --end s are put in odom with the bag's TF; the floor is taken base_height
below the median base_link height along the path. Prints the rooms and writes <npz>_rooms.png.
"""

import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', 'src', 'lite3_obstacle_crossing'))

from bag_replay import TfBuffer, standing_odom  # noqa: E402
from lite3_obstacle_crossing.rooms import RoomParams, find_rooms, occupancy  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('npz')
    ap.add_argument('--end', type=float, default=1e9, help='s from bag start (before a fall)')
    ap.add_argument('--base-height', type=float, default=0.36)
    a = ap.parse_args()
    d = dict(np.load(a.npz))
    tf = TfBuffer(d['tf_t'], d['tf_names'], d['tf_v'])
    standing_odom(tf, d)
    lframe = str(d['lidar_frame'])
    off = np.concatenate([[0], np.cumsum(d['lidar_n'])])
    t0 = d['lidar_t'][0]
    pts, path = [], []
    for i, t in enumerate(d['lidar_t']):
        if t - t0 > a.end:
            break
        T, R = tf.lookup('odom', lframe, t), tf.lookup('odom', 'base_link', t)
        if T is None or R is None:
            continue
        raw = d['lidar'][off[i]:off[i + 1]].astype(float)
        raw = raw[np.isfinite(raw).all(1) & (np.linalg.norm(raw, axis=1) > 0.3)]
        pts.append(raw @ T[:3, :3].T + T[:3, 3])
        path.append(R[:3, 3])
    pts, path = np.concatenate(pts), np.array(path)
    floor = float(np.median(path[:, 2])) - a.base_height
    p = RoomParams()
    counts, tall, x0, y0 = occupancy(pts, floor, p)
    rooms = find_rooms(counts, tall, x0, y0, path[:, :2], p)
    print(f'{len(pts)} points, floor z {floor:.2f}, {len(rooms)} room(s):')
    for r in rooms:
        print(f'  room at ({r.x:+.2f}, {r.y:+.2f}) odom, {r.size_x:.1f} x {r.size_y:.1f} m, '
              f'{r.area:.2f} m2, {r.path_dist:.2f} m from the path, {r.tall_frac:.2f} above 1 m')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(8, 8))
        ext = [x0, x0 + counts.shape[0] * p.res, y0, y0 + counts.shape[1] * p.res]
        ax.imshow((counts >= p.min_points).T, origin='lower', extent=ext, cmap='Greys')
        ax.plot(path[:, 0], path[:, 1], 'b-', lw=1, label='dog path')
        for r in rooms:
            ax.add_patch(plt.Rectangle((r.x - r.size_x / 2, r.y - r.size_y / 2), r.size_x,
                                       r.size_y, fill=False, ec='r', lw=2))
            ax.text(r.x, r.y, 'room', color='r', ha='center')
        ax.set_aspect('equal')
        ax.legend()
        out = os.path.splitext(a.npz)[0] + '_rooms.png'
        fig.savefig(out, dpi=100)
        print('wrote', out)
    except ImportError:
        pass


if __name__ == '__main__':
    main()
