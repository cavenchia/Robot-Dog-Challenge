#!/usr/bin/env python3
"""capture.py: save the dog's colour-camera frames, one per Enter, with a manifest.csv row.

Run on the robot with ROS sourced. Do NOT prefix it with PYTHONPATH=. (that removes rclpy).
  python3 capture.py --label troughs --view floor --dist 0.5 --lighting lamps_on --location lab

Enter = save a photo.  Commands (type, then Enter):
  l <label>   v <view floor|base>   d <dist_m>   y <yaw_deg>   g <lighting>   w <location>
  s <reference|test|calibration|measure>   n <notes>   ? (show settings)   q (quit)
Sends nothing to the robot: it only subscribes to the camera.
"""
import argparse
import csv
import os
import threading
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

FIELDS = ['path', 'label', 'view', 'dist_m', 'yaw_deg', 'lighting', 'location', 'notes']
SPLITS = ('reference', 'test', 'calibration', 'measure')


class Grab(Node):
    def __init__(self, topic):
        super().__init__('capture_photos')
        self.msg, self.t = None, 0.0
        self.create_subscription(CompressedImage, topic, self.cb, qos_profile_sensor_data)

    def cb(self, m):
        self.msg, self.t = m, time.monotonic()


def save(node, st, root, counts):
    m = node.msg
    if m is None or time.monotonic() - node.t > 2.0:
        print('no fresh frame (none, or older than 2 s): check the camera topic')
        return
    ext = 'png' if 'png' in m.format.lower() else 'jpg'
    key = (st['split'], st['label'], st['view'])
    counts[key] = counts.get(key, 0) + 1
    name = f"{st['label']}_{st['view']}_{datetime.now():%Y%m%d-%H%M%S}_{counts[key]}.{ext}"
    if st['split'] in ('reference', 'test'):
        rel = os.path.join(st['split'], st['label'], st['view'], name)
    else:
        rel = os.path.join(st['split'], name)
    path = os.path.join(root, rel)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'wb') as f:
        f.write(bytes(m.data))
    man = os.path.join(root, 'manifest.csv')
    new = not os.path.exists(man) or os.path.getsize(man) == 0
    with open(man, 'a', newline='') as f:
        w = csv.DictWriter(f, FIELDS)
        if new:
            w.writeheader()
        w.writerow({'path': rel, 'label': st['label'], 'view': st['view'], 'dist_m': st['dist'],
                    'yaw_deg': st['yaw'], 'lighting': st['lighting'],
                    'location': st['location'], 'notes': st['notes']})
    print(f"saved {rel}  ({counts[key]} this session for {st['split']}/{st['label']}/{st['view']})")


def show(st):
    print('  ' + '  '.join(f'{k}={v}' for k, v in st.items()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', default='~/obstacle_pictures')
    ap.add_argument('--topic', default='/camera/color/image_raw/compressed')
    ap.add_argument('--label', default='floor_only')
    ap.add_argument('--view', default='floor', choices=['floor', 'base'])
    ap.add_argument('--split', default='reference', choices=SPLITS)
    ap.add_argument('--dist', default='0.5')
    ap.add_argument('--yaw', default='0')
    ap.add_argument('--lighting', default='')
    ap.add_argument('--location', default='')
    ap.add_argument('--notes', default='')
    a = ap.parse_args()
    root = os.path.expanduser(a.dir)
    os.makedirs(root, exist_ok=True)
    st = dict(label=a.label, view=a.view, split=a.split, dist=a.dist, yaw=a.yaw,
              lighting=a.lighting, location=a.location, notes=a.notes)
    rclpy.init()
    node = Grab(a.topic)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    counts = {}
    print(f'saving under {root}; waiting for {a.topic}. Enter = photo, q = quit, ? = settings')
    show(st)
    names = dict(l='label', v='view', s='split', d='dist', y='yaw', g='lighting',
                 w='location', n='notes')
    try:
        while True:
            line = input('> ').strip()
            if line == '':
                save(node, st, root, counts)
            elif line == 'q':
                break
            elif line == '?':
                show(st)
            else:
                cmd, _, val = line.partition(' ')
                val = val.strip()
                if cmd not in names:
                    print('unknown command; l v d y g w s n ? q')
                elif cmd == 'v' and val not in ('floor', 'base'):
                    print('view must be floor or base')
                elif cmd == 's' and val not in SPLITS:
                    print('split must be one of', SPLITS)
                elif cmd in ('d', 'y'):
                    try:
                        float(val)
                        st[names[cmd]] = val
                        show(st)
                    except ValueError:
                        print('needs a number')
                else:
                    st[names[cmd]] = val
                    show(st)
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        try:
            rclpy.shutdown()
        except Exception:
            pass
    total = sum(counts.values())
    print(f'done: {total} photos this session. manifest: {os.path.join(root, "manifest.csv")}')


if __name__ == '__main__':
    main()
