"""Top-down picture of challenge course yamls (one panel each), with the way out through the
curtain and the one without, and a check that every way out climbs the stairs.

  python3 tools/sim_preview/course_png.py out.png course1.yaml [course2.yaml ...]
"""
import math
import os
import sys

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import compose  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402


def cell_of(o):
    t = compose.thing(o)
    d = 0.25 if t in ('stairs', 'curtain') else 0.5
    y = math.radians(o['yaw_deg'])
    return int(o['x'] + d * math.cos(y)), int(o['y'] + d * math.sin(y))


def on_edge(o):
    """A curtain hung on a cell edge (real_course.py), not across a cell's middle."""
    if compose.thing(o) != 'curtain':
        return False
    return any(abs(v - round(v)) < 0.02 for v in (o['x'], o['y']))


def edge_front(o):
    y = math.radians(o['yaw_deg'])
    return int(o['x'] - 0.25 * math.cos(y)), int(o['y'] - 0.25 * math.sin(y))


def start_cell(sc):
    return int(sc['start'][0]), int(sc['start'][1])


def check(sc):
    """(stairs on every way out, cells without the curtain, cells through it, total)"""
    info = sc['arena_info']
    cols, rows = info['cols'], info['rows']
    walls = [o for o in sc['world'] if o['type'] == 'wall']

    def walled(c, d):
        if d[0]:
            x = c[0] + (1 if d[0] > 0 else 0)
            return any(abs(w['x1'] - x) < 1e-3 and abs(w['x2'] - x) < 1e-3 and
                       min(w['y1'], w['y2']) <= c[1] + 0.05 and
                       max(w['y1'], w['y2']) >= c[1] + 0.95 for w in walls)
        y = c[1] + (1 if d[1] > 0 else 0)
        return any(abs(w['y1'] - y) < 1e-3 and abs(w['y2'] - y) < 1e-3 and
                   min(w['x1'], w['x2']) <= c[0] + 0.05 and
                   max(w['x1'], w['x2']) >= c[0] + 0.95 for w in walls)
    things = {cell_of(o): compose.thing(o) for o in sc['world']
              if o['type'] not in ('wall', 'floor_platform') and not on_edge(o)}
    # a curtain on a cell edge (real_course.py) blocks that edge, not a cell
    cur_edges = {frozenset((cell_of(o), edge_front(o))) for o in sc['world']
                 if compose.thing(o) == 'curtain' and on_edge(o)}
    ex = (int(info['exit'][0]), rows - 1)
    s0 = start_cell(sc)

    def path(skip):
        prev = {s0: None}
        todo = [s0]
        while todo:
            c = todo.pop(0)
            for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                n = (c[0] + d[0], c[1] + d[1])
                if 0 <= n[0] < cols and 0 <= n[1] < rows and n not in prev and \
                        things.get(n) not in skip and not walled(c, d) and \
                        not ('curtain' in skip and frozenset((c, n)) in cur_edges):
                    prev[n] = c
                    todo.append(n)
        if ex not in prev:
            return None
        p = [ex]
        while prev[p[-1]] is not None:
            p.append(prev[p[-1]])
        return p[::-1]
    no_stairs = path({'stairs'})
    lng, sht = path({'curtain'}), path(set())
    return no_stairs is None, lng, sht, cols * rows


def _rgb(colour):
    return tuple(float(v) for v in colour.split()[:3])


def draw_rooms(ax, sc):
    """Scene rooms (rooms.py) from above: each prop's footprint, tallest on top, and the type."""
    if not sc.get('rooms'):
        return
    from lite3_gazebo_sim.rooms import ROOMS
    for r in sc['rooms']:
        o = {'x': r['x'], 'y': r['y'], 'yaw_deg': r['yaw_deg']}
        ax.add_patch(plt.Rectangle((r['cell'][0] + 0.03, r['cell'][1] + 0.03), 0.94, 0.94,
                                   fc='#e8f0ff', ec='#3f6fb5', lw=1.5, ls='--', zorder=1.5))
        for _, (du, dv, dz), (u, v, z), col in sorted(ROOMS[r['type']], key=lambda p: p[2][2]):
            ax.add_patch(Polygon(compose.rect(o, u - du / 2, u + du / 2, v - dv / 2, v + dv / 2),
                                 fc=_rgb(col), ec='#333', lw=0.4, zorder=2.5))
        ax.text(r['cell'][0] + 0.5, r['cell'][1] + 0.86, r['type'].replace('room_', '').upper(),
                ha='center', fontsize=6.5, weight='bold', zorder=6, color='#163d7a',
                bbox=dict(fc='white', ec='none', alpha=0.8, pad=0.5))


def draw(ax, sc, title):
    for o in sc['world']:
        if o['type'] == 'floor_platform':
            h = o['size'] / 2
            ax.add_patch(plt.Rectangle((o['x'] - h, o['y'] - h), o['size'], o['size'],
                                       fc='#f4efe6', ec='#ddd', zorder=1))
    compose.draw_world(ax, sc)
    forced, lng, sht, n = check(sc)
    H = sc['arena_info']['rows']

    def line(route, col, off):
        if not route:
            return
        xs = [c[0] + 0.5 + off for c in route]
        ys = [c[1] + 0.5 + off for c in route]
        ax.plot(xs + [xs[-1]], ys + [H + 0.6], color=col, lw=2.5, alpha=0.85, zorder=5,
                solid_capstyle='round')
    line(lng, '#2a6fdb', -0.12)
    line(sht, '#d81b60', 0.12)
    for o in sc['world']:
        t = compose.thing(o)
        if t in ('wall', 'floor_platform'):
            continue
        x, y = cell_of(o)
        big = t in ('stairs', 'curtain')
        lab = t.upper() if big else t.replace('terrain_', '')
        if o.get('lift'):
            lab += ' (box)'
        ty = y + 0.82
        if t == 'curtain' and on_edge(o):
            ty = y + 0.62               # under the tile's own label
        ax.text(x + 0.5, ty, lab,
                ha='center', fontsize=8 if big else 6, weight='bold', zorder=6, color='#222',
                bbox=dict(fc='white', ec='none', alpha=0.75, pad=0.5))
    draw_rooms(ax, sc)
    for o in sc.get('objectives', []):
        if o['type'].startswith('room_'):
            continue
        # drawn a little off the wall, on the side the panel faces
        fy = math.radians(o.get('yaw_deg', 0.0))
        ax.plot(o['x'] + 0.07 * math.cos(fy), o['y'] + 0.07 * math.sin(fy),
                marker='s' if o['type'] == 'qr_code' else '*',
                color='#6a1b9a' if o['type'] == 'qr_code' else '#c62828', ms=6, zorder=7)
    s0 = start_cell(sc)
    ax.text(s0[0] + 0.5, s0[1] + 0.15, 'START', ha='center', fontsize=8, weight='bold', color='#1b5e20', zorder=7)
    ax.text(sc['arena_info']['exit'][0], H + 0.75, 'EXIT', ha='center', fontsize=9,
            weight='bold', color='#1b5e20')
    pl = f'{len(lng)}/{n} ({100 * len(lng) / n:.0f}%)' if lng else 'none'
    ps = f'{len(sht)}/{n} ({100 * len(sht) / n:.0f}%)'
    ax.set_title(f'{title}\nno curtain {pl}  |  curtain {ps}\n'
                 f'stairs on every way out: {"yes" if forced else "NO"}', fontsize=9)
    ax.set_xlim(-0.3, sc['arena_info']['cols'] + 0.3)
    ax.set_ylim(-0.3, H + 1.0)
    ax.set_aspect('equal')
    ax.axis('off')
    return forced, lng, sht


def unit_cells(sc):
    """The course scaled to 1 m cells (booklet v5 courses are 1.02 m): the drawing and the
    route checks index cells by int(x)."""
    c = sc.get('arena_info', {}).get('cell', 1.0)
    if abs(c - 1.0) < 1e-6:
        return sc
    for o in sc.get('world', []) + sc.get('objectives', []) + sc.get('rooms', []):
        for k in ('x', 'y', 'x1', 'y1', 'x2', 'y2'):
            if k in o:
                o[k] = o[k] / c
    ex = sc['arena_info'].get('exit')
    if ex:
        sc['arena_info']['exit'] = [ex[0] / c, ex[1] / c]
    sc['arena_info']['cell'] = 1.0
    return sc


def main():
    out, files = sys.argv[1], sys.argv[2:]
    n = len(files)
    ncol = min(5, n)
    nrow = (n + ncol - 1) // ncol
    fig, axs = plt.subplots(nrow, ncol, figsize=(3.4 * ncol, 5.6 * nrow), dpi=130, squeeze=False)
    for ax in axs.flat[n:]:
        ax.axis('off')
    for ax, f in zip(axs.flat, files):
        sc = unit_cells(yaml.safe_load(open(f)))
        r = draw(ax, sc, os.path.splitext(os.path.basename(f))[0])
        print(f, 'stairs forced' if r[0] else 'STAIRS AVOIDABLE', len(r[1] or []), len(r[2]))
    extra = []
    if any(yaml.safe_load(open(f)).get('rooms') for f in files):
        extra = [plt.Line2D([], [], color='#3f6fb5', lw=1.5, ls='--', label='scene room (dead end)'),
                 plt.Line2D([], [], color='#c62828', marker='*', lw=0, ms=8, label='survivor'),
                 plt.Line2D([], [], color='#6a1b9a', marker='s', lw=0, ms=6, label='QR code')]
    fig.legend(handles=extra + [plt.Line2D([], [], color='#2a6fdb', lw=3, label='way out without the curtain'),
                        plt.Line2D([], [], color='#d81b60', lw=3, label='way out through the curtain')],
               loc='lower center', ncol=2 + len(extra), frameon=False, fontsize=10)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(out, bbox_inches='tight')


if __name__ == '__main__':
    main()
