#!/usr/bin/env python3
"""Side-by-side pictures of the grid costmap (lite3_navigation/grid_costmap.py) from a run's
dumps (LITE3_GRID_DUMP=<dir>): what Nav2 plans on today vs what the cell grid makes of it.

  python3 tools/grid_costmap_viz.py <dump dir> out.png             # the last dump
  python3 tools/grid_costmap_viz.py <dump dir> out.mp4 --every 2   # an animation
  python3 tools/grid_costmap_viz.py <dump dir> out.png --frame 120

Panels: 1 the SLAM map with the cell grid and each edge's label (red wall, green open, grey
unseen); 2 the grid costmap the labels draw (walls on the grid lines, cell-centre lanes);
3 Nav2's global costmap as the run saw it (in a run with the switch off: SLAM + LiDAR marks
+ inflation; with it on: the grid map + the short live layer + inflation).
"""
import argparse
import glob
import json
import math
import os
import subprocess
import tempfile

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import ListedColormap  # noqa: E402


def to_map(u, v, start):
    sx, sy, syaw = start
    c, s = math.cos(syaw), math.sin(syaw)
    return sx + c * u - s * v, sy + s * u + c * v


def extent(info, shape):
    res, ox, oy = info
    return [ox, ox + shape[1] * res, oy, oy + shape[0] * res]


def occ_rgb(a):
    """-1 unknown light grey, 0 white, 1-99 shades of blue (lane cost), 100 black."""
    rgb = np.ones(a.shape + (3,))
    rgb[a < 0] = (0.80, 0.80, 0.82)
    mid = (a > 0) & (a < 90)
    t = np.clip(a / 40.0, 0, 1)
    for k, c in enumerate((0.55, 0.70, 0.95)):
        rgb[..., k] = np.where(mid, 1.0 - t * (1.0 - c), rgb[..., k])
    rgb[(a >= 90) & (a < 100)] = (0.85, 0.45, 0.10)     # wall drawn under lethal by the dog
    rgb[a >= 100] = (0.05, 0.05, 0.08)
    return rgb


def cost_rgb(c):
    """Nav2 costmap message values: -1 unknown, 0 free, 1-98 inflation, 99 inscribed, 100
    lethal."""
    c = c.astype(np.int16)
    rgb = np.ones(c.shape + (3,))
    rgb[c < 0] = (0.80, 0.80, 0.82)
    m = (c > 0) & (c < 99)
    t = np.clip(c / 98.0, 0, 1)
    rgb[..., 0] = np.where(m, 1.0 - 0.05 * t, rgb[..., 0])
    rgb[..., 1] = np.where(m, 1.0 - 0.75 * t, rgb[..., 1])
    rgb[..., 2] = np.where(m, 1.0 - 0.85 * t, rgb[..., 2])
    rgb[c == 99] = (0.75, 0.10, 0.45)
    rgb[c >= 100] = (0.05, 0.05, 0.08)
    return rgb


def draw_grid(ax, d, labels=True):
    start, b, cell = tuple(d['start']), tuple(d['bounds']), float(d['cell'])
    xmin, xmax, ymin, ymax = b
    ni = int(round((xmax - xmin) / cell))
    nj = int(round((ymax - ymin) / cell))
    lab = json.loads(str(d['labels'])) if labels else {}
    col = {'wall': '#d62728', 'open': '#2ca02c'}
    for i in range(ni + 1):
        for j in range(nj):
            u = xmin + i * cell
            p0, p1 = to_map(u, ymin + j * cell, start), to_map(u, ymin + (j + 1) * cell, start)
            k = lab.get(f'u,{i},{j}')
            ax.plot([p0[0], p1[0]], [p0[1], p1[1]], color=col.get(k, '#9a9a9a'),
                    lw=3.0 if k == 'wall' else 1.6, ls='-' if k else ':', alpha=0.9)
    for j in range(nj + 1):
        for i in range(ni):
            v = ymin + j * cell
            p0, p1 = to_map(xmin + i * cell, v, start), to_map(xmin + (i + 1) * cell, v, start)
            k = lab.get(f'v,{i},{j}')
            ax.plot([p0[0], p1[0]], [p0[1], p1[1]], color=col.get(k, '#9a9a9a'),
                    lw=3.0 if k == 'wall' else 1.6, ls='-' if k else ':', alpha=0.9)


def draw_obstacles(ax, d):
    """Obstacle cells (whole cells from the detector's footprints) as orange outlines."""
    if 'obst' not in d:
        return
    start, b, cell = tuple(d['start']), tuple(d['bounds']), float(d['cell'])
    for i, j in np.asarray(d['obst']).reshape(-1, 2):
        u0, v0 = b[0] + i * cell + 0.06, b[2] + j * cell + 0.06
        u1, v1 = u0 + cell - 0.12, v0 + cell - 0.12
        pts = [to_map(u, v, start) for u, v in ((u0, v0), (u1, v0), (u1, v1), (u0, v1), (u0, v0))]
        ax.plot([p[0] for p in pts], [p[1] for p in pts], color='#ff7f0e', lw=1.5, ls='--')


def draw_robot(ax, d):
    if 'robot' not in d:
        return
    x, y, yaw = d['robot']
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(0.33, 0.20), (0.33, -0.20), (-0.33, -0.20), (-0.33, 0.20), (0.33, 0.20)]
    ax.plot([x + c * a - s * b for a, b in pts], [y + s * a + c * b for a, b in pts],
            color='#1f77b4', lw=2)
    ax.arrow(x, y, 0.3 * c, 0.3 * s, head_width=0.08, color='#1f77b4')


def frame(d, out, title=''):
    info = tuple(d['info'])
    slam, grid = d['slam'], d['grid']
    start, b = tuple(d['start']), tuple(d['bounds'])
    corners = [to_map(u, v, start) for u in (b[0], b[1]) for v in (b[2], b[3])]
    xs, ys = [p[0] for p in corners], [p[1] for p in corners]
    lim = (min(xs) - 0.8, max(xs) + 1.4, min(ys) - 0.8, max(ys) + 1.4)
    fig, axes = plt.subplots(1, 3, figsize=(16, 6.4), dpi=110)
    panels = [
        ('SLAM map + cell-edge labels\n(red wall, green open, dotted unseen, orange = obstacle cell)',
         occ_rgb(slam), info, slam.shape, True),
        ('Grid costmap: drawn from the labels\n(walls on grid lines, blue = off the lanes)',
         occ_rgb(grid), info, grid.shape, True),
    ]
    if 'cost' in d:
        panels.append(('Nav2 global costmap in this run\n(dark red = inscribed, black = lethal)',
                       cost_rgb(d['cost']), tuple(d['cost_info']), d['cost'].shape, False))
    for ax, (t, img, inf, shp, grid_on) in zip(axes, panels):
        ax.imshow(img, origin='lower', extent=extent(inf, shp), interpolation='nearest')
        draw_grid(ax, d, labels=grid_on)
        if grid_on:
            draw_obstacles(ax, d)
        draw_robot(ax, d)
        ax.set_xlim(lim[0], lim[1])
        ax.set_ylim(lim[2], lim[3])
        ax.set_aspect('equal')
        ax.set_title(t, fontsize=10)
        ax.tick_params(labelsize=7)
    for ax in axes[len(panels):]:
        ax.axis('off')
    fig.suptitle(f'{title}  t = {float(d["t"]):.0f} s', fontsize=12)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dump')
    ap.add_argument('out')
    ap.add_argument('--frame', type=int, default=-1)
    ap.add_argument('--every', type=int, default=3)
    ap.add_argument('--title', default='')
    ap.add_argument('--fps', type=int, default=6)
    a = ap.parse_args()
    files = sorted(glob.glob(os.path.join(a.dump, 'grid_*.npz')))
    files = [f for f in files if 'labels' in np.load(f).files]
    if not files:
        raise SystemExit('no dumps')
    if a.out.endswith('.png'):
        frame(np.load(files[a.frame]), a.out, a.title)
        return
    tmp = tempfile.mkdtemp()
    for k, f in enumerate(files[::a.every]):
        frame(np.load(f), os.path.join(tmp, f'f_{k:05d}.png'), a.title)
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(a.fps), '-i',
                    os.path.join(tmp, 'f_%05d.png'), '-vf', 'scale=trunc(iw/2)*2:trunc(ih/2)*2',
                    '-pix_fmt', 'yuv420p', a.out], check=True)


if __name__ == '__main__':
    main()
