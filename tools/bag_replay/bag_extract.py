#!/usr/bin/env python3
"""Pull what the obstacle detector needs out of a ROS 2 sqlite bag into one .npz.

Needs only python3 + numpy (no ROS), so it runs on the laptop, WSL or the group computer:

  python3 tools/bag_replay/bag_extract.py ~/bags/stairs1/stairs1_0.db3 stairs1.npz

Keeps all of /tf, /tf_static and /imu/data, the depth camera_info, and the depth image and /livox/points
at about --rate Hz (the detector processes at 5 Hz). Depth images are kept at every --stride'th
pixel (2: 320x240; the node samples 30k points per cloud anyway). stairs1: 116 MB.
"""

import argparse
import os

import numpy as np

from cdr import camera_info, image, imu, open_bag, point_cloud2, tf_message


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('db3')
    ap.add_argument('out')
    ap.add_argument('--rate', type=float, default=5.0)
    ap.add_argument('--stride', type=int, default=2)
    ap.add_argument('--depth-topic', default='/camera/depth/image_raw')
    ap.add_argument('--info-topic', default='/camera/depth/camera_info')
    ap.add_argument('--lidar-topic', default='/livox/points')
    ap.add_argument('--imu-topic', default='/imu/data')
    a = ap.parse_args()
    con, tid = open_bag(a.db3)
    gap = 0.95 / a.rate

    tf = []
    q = 'select data from messages where topic_id in (?, ?) order by timestamp'
    # a bag recorded without the nav stack running has /tf_static only
    for (d,) in con.execute(q, (tid.get('/tf', -1), tid.get('/tf_static', -1))):
        for t, parent, child, tr, rot in tf_message(d):
            tf.append((t, parent + '>' + child, tr + rot))
    q1 = 'select data from messages where topic_id = ? order by timestamp'
    # LiDAR-only bags (the dog runs camera:=false since 2026-11-20): no depth, empty arrays
    has_depth = a.info_topic in tid and a.depth_topic in tid
    info = camera_info(con.execute(q1 + ' limit 1', (tid[a.info_topic],)).fetchone()[0]) \
        if has_depth else (0, '', 0, 0, [1, 0, 0, 0, 1, 0, 0, 0, 1])
    dep_t, dep, last = [], [], -1e9
    for (d,) in (con.execute(q1, (tid[a.depth_topic],)) if has_depth else []):
        t, frame, h, w, enc, step, data = image(d)
        if t - last < gap:
            continue
        assert enc in ('16UC1', 'mono16'), enc
        last = t
        dep_t.append(t)
        dep.append(np.frombuffer(bytes(data), np.uint16).reshape(h, w)[::a.stride, ::a.stride].copy())
    lid_t, lid, last = [], [], -1e9
    for (d,) in con.execute(q1, (tid[a.lidar_topic],)):
        t, lframe, fields, step, data = point_cloud2(d)
        if t - last < gap:
            continue
        last = t
        off = {f[0]: f[1] for f in fields}
        raw = np.frombuffer(bytes(data), np.uint8).reshape(-1, step)
        xyz = np.stack([raw[:, off[c]:off[c] + 4].copy().view(np.float32)[:, 0] for c in 'xyz'], 1)
        lid_t.append(t)
        lid.append(xyz)
    # /imu/data on unit 07 is stamped with the dog's own clock (a few hundred s since boot), not
    # ROS time: keep the bag's receive time as well
    imu_t, imu_rx, imu_v, imu_frame = [], [], [], ''
    if a.imu_topic in tid:
        q2 = 'select timestamp, data from messages where topic_id = ? order by timestamp'
        for rx, d in con.execute(q2, (tid[a.imu_topic],)):
            t, imu_frame, q, acc = imu(d)
            imu_t.append(t)
            imu_rx.append(rx * 1e-9)
            imu_v.append(q + acc)
    np.savez_compressed(
        a.out, tf_t=np.array([r[0] for r in tf]), tf_names=np.array([r[1] for r in tf]),
        tf_v=np.array([r[2] for r in tf]), K=np.array(info[4]), depth_frame=info[1],
        stride=a.stride, depth_t=np.array(dep_t),
        depth=np.stack(dep) if dep else np.zeros((0, 1, 1), np.uint16), lidar_frame=lframe,
        lidar_t=np.array(lid_t), lidar_n=np.array([len(x) for x in lid]),
        lidar=np.concatenate(lid), imu_t=np.array(imu_t), imu_rx=np.array(imu_rx), imu_v=np.array(imu_v).reshape(-1, 7),
        imu_frame=imu_frame)
    print(f'{a.db3}: {len(tf)} transforms, {len(dep_t)} depth, {len(lid_t)} lidar -> '
          f'{a.out} ({os.path.getsize(a.out) / 1e6:.0f} MB)')


if __name__ == '__main__':
    main()
