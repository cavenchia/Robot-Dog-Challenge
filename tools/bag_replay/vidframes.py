#!/usr/bin/env python3
"""Dump the colour camera frames of a bag at a fixed rate (header time) for a preview video.

  python3 vidframes.py <bag.db3> <out_dir> 10
  ffmpeg -framerate 10 -i <out_dir>/f%05d.jpg -c:v libx264 -crf 20 -pix_fmt yuv420p camera.mp4

<out_dir>/times.txt lists each frame's header time, for preview_video.py.
"""
import os
import sys

from cdr import Reader, open_bag

db3, out, fps = sys.argv[1], sys.argv[2], float(sys.argv[3])
os.makedirs(out, exist_ok=True)
con, tid = open_bag(db3)
nxt = None
n = 0
with open(os.path.join(out, 'times.txt'), 'w') as tf:
    for (d,) in con.execute('select data from messages where topic_id=? order by timestamp',
                            (tid['/camera/color/image_raw/compressed'],)):
        r = Reader(d)
        t, f = r.header()
        fmt = r.string()
        data = r.blob()
        if nxt is None:
            nxt = t
        if t + 1e-3 < nxt:
            continue
        open(os.path.join(out, f'f{n:05d}.jpg'), 'wb').write(bytes(data))
        tf.write(f'{n} {t:.3f}\n')
        n += 1
        nxt += 1.0 / fps
print(n, 'frames')
