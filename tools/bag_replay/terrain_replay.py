#!/usr/bin/env python3
"""Run the terrain classifier (terrain_classifier.py) over a recorded bag, no ROS needed.

  python3 tools/bag_replay/bag_extract.py ~/bags/0123_troughs_a_1/0123_troughs_a_1_0.db3 a1.npz
  python3 tools/bag_replay/terrain_replay.py a1.npz --csv a1.csv
  python3 tools/bag_replay/terrain_replay.py a1.npz --expect troughs      # exit 1 if it disagrees

Prints one line per depth frame (distance to the cell edge, the scores, the guess) and the
smoothed Voter decision at the end of each second. Uses the depth camera only (the LiDAR cannot
see low cells). The dog must be standing on flat floor 1-2 m from the cell for a few seconds
in the bag. Takes the same --frame level correction as bag_replay.py.
"""
import argparse
import csv
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from bag_replay import TfBuffer, level_correction, depth_to_points  # noqa: E402,F401
from lite3_obstacle_crossing import terrain_classifier as tc  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('npz')
    ap.add_argument('--csv')
    ap.add_argument('--frame', default='level', choices=['level', 'odom'])
    ap.add_argument('--start', type=float, default=0.0)
    ap.add_argument('--end', type=float, default=1e9)
    ap.add_argument('--every', type=int, default=1, help='use every Nth depth frame')
    ap.add_argument('--expect', choices=['troughs', 'triangles', 'blocks', 'step', 'flat'])
    ap.add_argument('--param', action='append', default=[],
                    help='ClassifierParams override, e.g. --param dip_depth=0.05')
    a = ap.parse_args()

    p = tc.ClassifierParams()
    for kv in a.param:
        k, v = kv.split('=')
        p = type(p)(**{**p.__dict__, k: type(getattr(p, k))(float(v))})

    with np.load(a.npz) as z:
        d = {k: z[k] for k in z.files}
    tf = TfBuffer(d['tf_t'], d['tf_names'], d['tf_v'])
    K, stride = d['K'], int(d['stride']) if 'stride' in d else 2
    dframe = str(d['depth_frame']) if 'depth_frame' in d else 'camera_depth_optical_frame'
    C = np.eye(4)
    if a.frame == 'level':
        C[:3, :3] = level_correction(tf, d)
    t0 = d['depth_t'][0]
    voter, rows, final = tc.Voter(), [], {}
    last_print = -9.0
    for i, stamp in enumerate(d['depth_t']):
        if i % a.every or stamp - t0 < a.start or stamp - t0 > a.end:
            continue
        T, R = tf.lookup('odom', dframe, stamp), tf.lookup('odom', 'base_link', stamp)
        if T is None or R is None:
            continue
        T, R = C @ T, C @ R
        raw = depth_to_points(d['depth'][i], K, stride)
        if len(raw) == 0:
            continue
        pts = raw @ T[:3, :3].T + T[:3, 3]
        yaw = math.atan2(R[1, 0], R[0, 0])
        u, v = tc.to_robot_frame(pts, R[:2, 3], yaw)
        fz = tc.floor_height(u, v, pts[:, 2], p)
        if not math.isfinite(fz):
            continue
        g = tc.classify_points(u, v, pts[:, 2] - fz, p)
        voter.add(g)
        dec = voter.decision()
        f = g.features
        rows.append(dict(t=round(stamp - t0, 2), guess=g.kind, score=round(g.score, 2),
                         edge=f.get('edge_dist'), skew=f.get('edge_skew_deg'),
                         step=f.get('entry_step'), decision=dec['kind'] if dec else '',
                         **{f'sc_{k}': round(s, 2) for k, s in g.scores.items()}))
        if dec:
            final = dec
        if stamp - t0 - last_print >= 1.0:
            last_print = stamp - t0
            e = f.get('edge_dist')
            print(f't={stamp - t0:6.1f}s edge={"  -  " if e is None else f"{e:4.2f}m"} '
                  f'guess={g.kind:9s} score={g.score:.2f} scores={ {k: round(s, 2) for k, s in g.scores.items()} } '
                  f'-> vote={dec["kind"] if dec else "(none yet)"}')
    if a.csv and rows:
        keys = sorted({k for r in rows for k in r})
        with open(a.csv, 'w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=keys)
            w.writeheader()
            w.writerows(rows)
        print(f'wrote {a.csv}')
    kinds = [r['guess'] for r in rows]
    print('\nframes:', len(rows), ' guesses:', {k: kinds.count(k) for k in sorted(set(kinds))})
    print('last stable vote:', final.get('kind', 'none'), final if final else '')
    if a.expect:
        ok = final.get('kind') == a.expect
        print('EXPECTED', a.expect, '->', 'MATCH' if ok else 'MISMATCH')
        sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
