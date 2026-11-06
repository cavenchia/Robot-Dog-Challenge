#!/usr/bin/env python3
"""Side-by-side preview video of a replayed bag: the colour camera on the left, the detector's view
on the right (the depth map so far, the dog's path, every classified candidate as it is seen, and
the tracks with their current type).

Inputs:
  camera mp4 + times.txt  from bags\\_replay\\tools\\vidframes.py (frames at a fixed rate, header
                          time per frame), then `ffmpeg -framerate 10 -i frames/f%05d.jpg ...`
  replay prefix           from `bag_replay.py <npz> --out <prefix> --dump`
  npz                     the same extract (for the replay's time zero)

  python3 tools/bag_replay/preview_video.py camera.mp4 times.txt <prefix> <npz> out.mp4 --speed 2
"""
import argparse
import json
import math
import subprocess

import numpy as np

COLOURS = {'stairs': 'red', 'terrain_blocks': 'orange', 'terrain_cell': 'magenta',
           'terrain_triangles': 'brown', 'curtain': 'cyan', 'course_step': 'blue', 'unknown': 'grey'}
GAIT = {'stairs': 'H-Step', 'terrain_blocks': 'H-Step', 'terrain_cell': 'General',
        'terrain_triangles': 'General', 'course_step': 'General', 'curtain': 'flat', 'unknown': '?'}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('camera')
    ap.add_argument('times')
    ap.add_argument('prefix')
    ap.add_argument('npz')
    ap.add_argument('out')
    ap.add_argument('--speed', type=float, default=2.0)
    ap.add_argument('--src-fps', type=float, default=10.0)
    ap.add_argument('--cell', type=float, default=0.03)
    a = ap.parse_args()

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    with np.load(a.npz) as z:
        t0 = min(z['depth_t'][0], z['lidar_t'][0])
    times = np.loadtxt(a.times)[:, 1] - t0
    rep = json.load(open(a.prefix + '.json'))
    timeline = json.load(open(a.prefix + '_timeline.json'))
    tl_t = np.array([s['t'] for s in timeline])
    with np.load(a.prefix + '_clouds.npz') as z:
        ct, pts = z['t'], z['pts']
    path = np.array(rep['path'])
    cands = [c for c in rep['candidates'] if c['src'] == 'depth']
    cand_t = np.array([c['t'] for c in cands])

    # map grid around the path
    lo = np.minimum(path[:, 1:3].min(0) - 1.5, path[:, 1:3].max(0) - 4.5)
    hi = np.maximum(path[:, 1:3].max(0) + 1.5, path[:, 1:3].min(0) + 4.5)
    sel = np.all((pts[:, :2] > lo) & (pts[:, :2] < hi), axis=1) & (pts[:, 2] > -0.15) & \
        (pts[:, 2] < 0.8)
    ct, pts = ct[sel], pts[sel]
    order = np.argsort(ct, kind='stable')
    ct, pts = ct[order], pts[order]
    nx, ny = (np.ceil((hi - lo) / a.cell)).astype(int)
    grid = np.full((ny, nx), np.nan)
    gi = ((pts[:, 0] - lo[0]) / a.cell).astype(int).clip(0, nx - 1)
    gj = ((pts[:, 1] - lo[1]) / a.cell).astype(int).clip(0, ny - 1)

    fig = plt.figure(figsize=(16, 7.2), dpi=80)
    axc = fig.add_axes([0.0, 0.0, 0.5, 0.93])
    axm = fig.add_axes([0.53, 0.06, 0.32, 0.86])
    axt = fig.add_axes([0.86, 0.06, 0.14, 0.86])
    axc.axis('off')
    axt.axis('off')
    W, H = 640, 480
    cam = axc.imshow(np.zeros((H, W, 3), np.uint8))
    img = axm.imshow(grid, origin='lower', extent=[lo[0], hi[0], lo[1], hi[1]], cmap='viridis',
                     vmin=-0.05, vmax=0.45, interpolation='nearest')
    axm.set_xlabel('x (m)')
    axm.set_ylabel('y (m)')
    axm.set_title('detector view: height above the floor under the dog', fontsize=10)
    trail, = axm.plot([], [], 'k-', lw=1.2)
    dog, = axm.plot([], [], 'o', color='white', mec='black', ms=7)
    head, = axm.plot([], [], 'k-', lw=2.5)
    dots = axm.scatter([], [], s=10)
    title = fig.text(0.01, 0.955, '', fontsize=14, family='monospace')
    status = fig.text(0.53, 0.955, '', fontsize=11, family='monospace')
    track_txt = axt.text(0.0, 1.0, '', va='top', fontsize=10, family='monospace')
    for k, (ty, col) in enumerate(COLOURS.items()):
        axt.text(0.0, 0.32 - 0.04 * k, f'■ {ty} ({GAIT[ty]})', color=col, fontsize=9)
    axt.text(0.0, 0.36, 'colours:', fontsize=9)
    arrows = []

    dec = subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-i', a.camera, '-f', 'rawvideo',
                            '-pix_fmt', 'rgb24', '-'], stdout=subprocess.PIPE)
    fig.canvas.draw()
    w, h = fig.canvas.get_width_height()
    enc = subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo',
                            '-pix_fmt', 'rgba', '-s', f'{w}x{h}', '-r', str(a.src_fps * a.speed),
                            '-i', '-', '-c:v', 'libx264', '-crf', '23', '-pix_fmt', 'yuv420p',
                            '-movflags', '+faststart', a.out], stdin=subprocess.PIPE)
    k_pts = 0
    for n, t in enumerate(times):
        raw = dec.stdout.read(W * H * 3)
        if len(raw) < W * H * 3:
            break
        cam.set_data(np.frombuffer(raw, np.uint8).reshape(H, W, 3))
        k1 = np.searchsorted(ct, t, side='right')
        if k1 > k_pts:
            grid[gj[k_pts:k1], gi[k_pts:k1]] = pts[k_pts:k1, 2]
            k_pts = k1
            img.set_data(grid)
        pm = path[:, 0] <= t
        if pm.any():
            trail.set_data(path[pm, 1], path[pm, 2])
            p = path[pm][-1]
            dog.set_data([p[1]], [p[2]])
            head.set_data([p[1], p[1] + 0.35 * math.cos(p[3])], [p[2], p[2] + 0.35 * math.sin(p[3])])
            pose = f'z {p[4]:+.2f} m  roll {p[5]:+5.1f}  pitch {p[6]:+5.1f}'
        else:
            pose = ''
        cm = cand_t <= t
        seen = [c for c, m in zip(cands, cm) if m and c['type']]
        if seen:
            dots.set_offsets([[c['x'], c['y']] for c in seen])
            dots.set_color([COLOURS.get(c['type'], 'grey') for c in seen])
            dots.set_alpha(0.35)
        now = [c for c in seen if t - c['t'] < 0.6]
        st = ', '.join(f"{c['type']} @{c['dist']:.1f}m" for c in now[-3:]) or '-'
        status.set_text(f'seeing: {st}')
        title.set_text(f't = {t:6.1f} s   ({a.speed:g}x)   {pose}')
        for ar in arrows:
            ar.remove()
        arrows = []
        k = np.searchsorted(tl_t, t, side='right') - 1
        lines = ['tracks:']
        if k >= 0:
            for tr in timeline[k]['tracks']:
                if not tr['confirmed'] or tr['type'] is None:
                    continue
                col = COLOURS.get(tr['type'], 'grey')
                yaw = math.radians(tr['yaw'])
                arrows.append(axm.arrow(tr['x'], tr['y'], 0.3 * math.cos(yaw), 0.3 * math.sin(yaw),
                                        width=0.03, color=col))
                if tr['type'] != 'unknown':      # unknown: LiDAR-only wall clusters, mostly
                    arrows.append(axm.text(tr['x'] + 0.05, tr['y'] - 0.18, f"#{tr['id']}",
                                           color=col, fontsize=9, weight='bold'))
                    lines.append(f"#{tr['id']:<3}{tr['type'][:12]}")
        track_txt.set_text('\n'.join(lines[:16]))
        fig.canvas.draw()
        enc.stdin.write(fig.canvas.buffer_rgba())
        if n % 200 == 0:
            print(f'{n}/{len(times)}', flush=True)
    enc.stdin.close()
    enc.wait()
    dec.kill()


if __name__ == '__main__':
    main()
