"""Turn a record_run.py recording into a preview video (MP4 + GIF) and a summary PNG.

  python3 tools/sim_preview/compose.py RUN_DIR OUT_PREFIX "Title"
"""
import bisect
import json
import math
import os
import subprocess
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from matplotlib.patches import Polygon, FancyArrow  # noqa: E402
from PIL import Image  # noqa: E402

_SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src')
sys.path[:0] = [os.path.join(_SRC, 'lite3_gazebo_sim'), os.path.join(_SRC, 'lite3_obstacle_crossing')]
from lite3_gazebo_sim.practice import (DWELL, POINTS, _walls, course_missions,  # noqa: E402
                                       objective_seen, wrap_deg)

OBJ_NAME = {'qr_code': 'QR code', 'survivor': 'survivor'}
OBJ_MARK = {'qr_code': 's', 'survivor': 'o'}
GOT_COL, NIL_COL = '#2e7d32', '#ef6c00'     # scored / scanned but not scored


def score_scans(sc, scanned, credited):
    """[(t, index, objective, name, points, why)] for every scan: points from the booklet's
    M01-M05 (practice.course_missions, POINTS) for the first scan of a credited mission item,
    else 0 with why it earns nothing (caven 2026-11-15: show the scans that don't count)."""
    objs = sc.get('objectives', [])
    mid = {k: m for m, k in course_missions(sc)}
    out, got = [], set()
    for t, k, name in scanned:
        if k >= len(objs):
            continue
        o = objs[k]
        if k in got:
            pts, why = 0, 'already scored'
        elif k not in credited:
            pts, why = 0, 'no 3 s square hold'
        elif k not in mid:
            pts, why = 0, 'not a mission item'
        else:
            got.add(k)
            pts, why = POINTS.get(mid[k], 0), None
        out.append((t, k, o, name, pts, why if why else mid[k]))
        if why:
            out[-1] = out[-1][:5] + ('not scored: ' + why,)
    return out


def mission_scans(rec):
    """(scans, [(t, name)] sending, [(t, name)] failed) from the mission's /mission/scan
    messages: every successful scan (seen, walked up to, held square on for 3 s while sending
    the image to the VLM server; caven 2026-11-12) with its points or why it scores nothing
    (score_scans), every "sending" moment and every hold that lost the item."""
    sc = rec['scenario']
    credited = set(rec.get('credited', []))
    scanned, sending, failed = [], [], []
    for t, e in rec.get('scans', []):
        if e['event'] == 'sending':
            sending.append((t, e['name']))
        elif e['event'] == 'failed':
            failed.append((t, e['name']))
        elif e['event'] == 'scanned':
            scanned.append((t, e['id'], e['name']))
    return score_scans(sc, scanned, credited), sending, failed


def scan_events(sc, track):
    """[(t, index, objective)] for each objective the scorer credits, at the moment it does:
    the dog held one view (within 0.1 m and 10 deg, as practice.py records them) for the
    objective's dwell, facing it. The scene-check stops."""
    objs, walls = sc.get('objectives', []), _walls(sc)
    views = []
    for t, x, y, yd, _ in track:
        if not views or math.hypot(x - views[-1][0], y - views[-1][1]) > 0.1 or \
                abs(wrap_deg(yd - views[-1][2])) > 10.0:
            views.append([x, y, yd, t, t])
        else:
            views[-1][4] = t
    out = []
    for i, o in enumerate(objs):
        need = DWELL.get(o['type'], 0.0)
        for v in views:
            if objective_seen(o, [v], walls):
                out.append((v[3] + need, i, o))
                break
    return sorted(out, key=lambda e: e[0])

GAIT_COL = {'flat_slow': '#2a6fdb', 'flat_medium': '#2a6fdb', 'flat_fast': '#2a6fdb',
            'rug_h_step': '#e8710a', 'rug_general': '#1e9e5a', 'flat_crawl': '#7a5af5'}
GAIT_NAME = {'flat_slow': 'flat (walk)', 'rug_h_step': 'H-Step (stairs)',
             'rug_general': 'General (terrain)'}
# detections, by detector type (obstacles.yaml)
TYPE_COL = {'stairs': '#8e44ad', 'terrain_triangles': '#a0522d', 'terrain_cell': '#a0522d',
            'terrain_blocks': '#e8710a', 'course_step': '#2a6fdb',
            'curtain': '#00897b', 'unknown': '#777777', 'blocked': '#c62828'}
CELL = '#e3c08f'
REAL_FILL = {'stairs': '#cfd3d8'}
# world entries are thing names (docs/NAMING.md); files from before 2026-11-06 used these
OLD_FILLS = {'slats': 'terrain_slats', 'pipe': 'terrain_pipe', 'diag': 'terrain_diagonal'}


def thing(o):
    t = o['type']
    if t == 'terrain_cell':
        return OLD_FILLS[o.get('fill', 'slats')]
    return {'terrain_box': 'terrain_triangles'}.get(t, t)


STEP = 0.5          # seconds of run per video frame
FPS = 10            # -> 5x real time


def rect(o, u0, u1, v0, v1):
    yaw = math.radians(o.get('yaw_deg', 0.0))
    c, s = math.cos(yaw), math.sin(yaw)
    return [(o['x'] + c * u - s * v, o['y'] + s * u + c * v)
            for u, v in ((u0, v0), (u1, v0), (u1, v1), (u0, v1))]


def draw_world(ax, sc):
    ar = sc.get('arena')
    if ar:
        ax.plot([ar['xmin'], ar['xmax'], ar['xmax'], ar['xmin'], ar['xmin']],
                [ar['ymin'], ar['ymin'], ar['ymax'], ar['ymax'], ar['ymin']], color='#444', lw=3,
                zorder=3)
    for o in sc['world']:
        t = thing(o)
        if t == 'wall':
            ax.plot([o['x1'], o['x2']], [o['y1'], o['y2']], color='#444', lw=3,
                    solid_capstyle='butt', zorder=3)
        elif t == 'stairs':
            ax.add_patch(Polygon(rect(o, 0, 0.5, -0.4, 0.4), fc=REAL_FILL[t], ec='#888', zorder=2))
            ax.add_patch(Polygon(rect(o, 0.18, 0.32, -0.4, 0.4), fc='#b7bcc2', ec='none',
                                 zorder=2))
            for pu in (0.195, 0.315):
                for pv in (0.43, -0.43):
                    q = rect(o, pu - 0.02, pu + 0.02, pv - 0.02, pv + 0.02)
                    ax.add_patch(Polygon(q, fc='#555', ec='none', zorder=3))
        elif t.startswith('terrain_'):
            w = o.get('width', 1.6 if t == 'terrain_triangles' else
                      1.9 if t in OLD_FILLS.values() else 1.1)
            d = o.get('depth', 1.1)
            ax.add_patch(Polygon(rect(o, 0, d, -w / 2, w / 2), fc=CELL, ec='#9c7a4b', zorder=2))
            if t == 'terrain_triangles':
                ax.add_patch(Polygon(rect(o, 0.03, d - 0.03, -w / 2 + 0.03, 0), fc='#cfa66c',
                                     ec='none', zorder=2))
            elif t == 'terrain_slats':
                for k in range(int((d - 0.2) / 0.3)):
                    u0 = 0.2 + 0.3 * k
                    ax.add_patch(Polygon(rect(o, u0, u0 + 0.09, -w / 2, w / 2), fc='#c9a470',
                                         ec='none', zorder=2))
            elif t == 'terrain_pipe':
                ax.add_patch(Polygon(rect(o, d / 2 - 0.055, d / 2 + 0.055, -w / 2, w / 2),
                                     fc='#f2f2f2', ec='#999', zorder=2))
            elif t == 'terrain_troughs':
                pitch = 0.23
                n = max(1, int((d - 0.06) // pitch))
                u0 = (d - (n * pitch - 0.06)) / 2
                for k in range(n):
                    a = u0 + k * pitch
                    ax.add_patch(Polygon(rect(o, a, a + 0.17, -w / 2 + 0.05, w / 2 - 0.05),
                                         fc='#8a6a3f', ec='none', zorder=2))
            elif t == 'terrain_blocks':
                n = 8
                for i in range(n):
                    for j in range(n):
                        if (i + j) % 2:
                            ax.add_patch(Polygon(rect(o, i * d / n, (i + 1) * d / n,
                                                      -w / 2 + j * w / n, -w / 2 + (j + 1) * w / n),
                                                 fc='#c9a470', ec='none', zorder=2))
            elif t == 'terrain_diagonal':
                for k in range(-6, 7):
                    off = 0.35 * k
                    pts = [(u, u - off) for u in np.linspace(0.15, d - 0.15, 40)
                           if abs(u - off) < w / 2 - 0.02]
                    if len(pts) > 2:
                        q = [rect(o, u, u, v, v)[0] for u, v in pts]
                        ax.plot([a[0] for a in q], [a[1] for a in q], color='#c9a470', lw=2.5,
                                zorder=2)
        elif t == 'curtain':
            g = o.get('gap', 1.0)
            a, b = rect(o, 0, 0, -g / 2, g / 2)[0], rect(o, 0, 0, -g / 2, g / 2)[3]
            ax.plot([a[0], b[0]], [a[1], b[1]], color='#d9a441', lw=4, ls=(0, (2, 1)), zorder=3)
            for v in (g / 2 - 0.035, -g / 2 + 0.035):
                ax.add_patch(Polygon(rect(o, -0.035, 0.035, v - 0.035, v + 0.035), fc='#8b5a2b',
                                     ec='none', zorder=3))


def view_bounds(sc, track):
    xs = [p[1] for p in track]
    ys = [p[2] for p in track]
    for o in sc['world']:
        if o['type'] == 'wall':
            continue
        xs.append(o['x'])
        ys.append(o['y'])
    info, ar = sc.get('arena_info'), sc.get('arena')
    if info:
        x0, x1, y0, y1 = -0.4, info['cols'] * info['cell'] + 0.4, -0.4, \
            info['rows'] * info['cell'] + 1.2
    elif ar:
        x0, x1, y0, y1 = ar['xmin'] - 0.3, ar['xmax'] + 0.3, ar['ymin'] - 0.3, ar['ymax'] + 0.3
    else:
        x0, x1, y0, y1 = min(xs) - 1, max(xs) + 1, min(ys) - 1, max(ys) + 1
    x0, x1 = min(x0, min(xs) - 0.5), max(x1, max(xs) + 0.5)
    y0, y1 = min(y0, min(ys) - 0.5), max(y1, max(ys) + 0.5)
    return x0, x1, y0, y1


def at(series, t):
    """Last entry of a [(t, ...)] list at or before t."""
    i = bisect.bisect_right([s[0] for s in series], t) - 1
    return series[i] if i >= 0 else None


def short_state(s):
    if not s:
        return ''
    return s.replace('_', ' ').lower()


def main():
    run_dir, out_prefix, title = sys.argv[1], sys.argv[2], sys.argv[3]
    rec = json.load(open(os.path.join(run_dir, 'recording.json')))
    sc, track = rec['scenario'], rec['track']
    frames_dir = os.path.join(run_dir, 'frames')
    cams = {'chase': [], 'overview': []}
    for t, cam, fn in rec['frames']:
        cams[cam].append((t, fn))
    t_end = track[-1][0] if track else rec['duration']
    t_start = track[0][0] if track else 0
    x0, x1, y0, y1 = view_bounds(sc, track)
    if 'scans' in rec:
        scans, sending, failed = mission_scans(rec)
    else:       # recordings from before 2026-11-12: the held-view rule
        held = scan_events(sc, track)
        scans = score_scans(sc, [(e[0], e[1], OBJ_NAME.get(e[2]['type'], '')) for e in held],
                            {e[1] for e in held})
        sending, failed = [], []

    W, H, DPI = 7.2, 7.2, 100
    fig = plt.figure(figsize=(W, H), dpi=DPI)
    ax = fig.add_axes([0.07, 0.20, 0.9, 0.73])
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect('equal', adjustable='box')
    ax.set_facecolor('#f4f4f2')
    ax.grid(True, color='#e2e2de', lw=0.6, zorder=0)
    ax.tick_params(labelsize=7, colors='#666')
    ax.set_xlabel('x (m)', fontsize=7, color='#666')
    ax.set_ylabel('y (m)', fontsize=7, color='#666')
    draw_world(ax, sc)
    scan_list = ax.text(0.015, 0.985, '', transform=ax.transAxes, fontsize=7.5,
                        family='monospace', va='top', ha='left', zorder=12, color='#1b5e20',
                        bbox=dict(fc='white', ec='#2e7d32', alpha=0.88, pad=3))
    nil_list = ax.annotate('', xy=(0, 0), xycoords=scan_list, xytext=(0, -6),
                           textcoords='offset points', fontsize=7.5, family='monospace',
                           va='top', ha='left', zorder=12, color='#8a3d00',
                           bbox=dict(fc='#fff3e0', ec=NIL_COL, alpha=0.9, pad=3))
    fig.suptitle(title, fontsize=12, fontweight='bold', x=0.07, ha='left', y=0.975)
    costmap_im = [None]
    trail = LineCollection([], linewidths=2.6, zorder=5)
    ax.add_collection(trail)
    dog = Polygon([[0, 0]] * 3, fc='#111', ec='white', lw=0.8, zorder=8)
    ax.add_patch(dog)
    dyn = []
    hud = fig.text(0.07, 0.148, '', fontsize=9, family='monospace', va='top', color='#222')
    # legend
    lx = 0.07
    for g in ('flat_slow', 'rug_h_step', 'rug_general'):
        fig.text(lx, 0.025, '━ ' + GAIT_NAME[g], color=GAIT_COL[g], fontsize=8,
                 fontweight='bold')
        lx += {'flat_slow': 0.14, 'rug_h_step': 0.17, 'rug_general': 0.2}[g]
    fig.text(lx, 0.025, '\u2501\u25b6 detected entry  \u2605 approach spot  \u25a0 costmap', fontsize=8, color='#444')
    fig.text(0.07, 0.005, '\u25a1 QR code  \u25cb survivor  green: scanned and scored, orange: scanned, not scored',
             fontsize=8, color='#444')

    def cost_at(t):
        cm = [c for c in rec['costmaps'] if c['t'] <= t]
        return cm[-1] if cm else None

    def draw(t, final=False):
        for a in dyn:
            a.remove()
        dyn.clear()
        cm = cost_at(t)
        if cm:
            g = np.load(os.path.join(frames_dir, cm['file'])).astype(float)
            rgba = np.zeros(g.shape + (4,))
            occ = g >= 65
            infl = (g > 0) & ~occ
            rgba[occ] = (0.85, 0.15, 0.15, 0.55)
            rgba[infl] = (0.95, 0.55, 0.45, 0.18)
            ext = (cm['ox'], cm['ox'] + g.shape[1] * cm['res'], cm['oy'],
                   cm['oy'] + g.shape[0] * cm['res'])
            if costmap_im[0] is None:
                costmap_im[0] = ax.imshow(rgba, origin='lower', extent=ext, zorder=1,
                                          interpolation='nearest')
            else:
                costmap_im[0].set_data(rgba)
                costmap_im[0].set_extent(ext)
        pts = [p for p in track if p[0] <= t]
        if len(pts) >= 2:
            segs = [[(a[1], a[2]), (b[1], b[2])] for a, b in zip(pts[:-1], pts[1:])]
            trail.set_segments(segs)
            trail.set_color([GAIT_COL.get(b[4], '#999') for b in pts[1:]])
        if pts:
            _, x, y, yd, gait = pts[-1]
            yaw = math.radians(yd)
            c, s = math.cos(yaw), math.sin(yaw)
            body = [(0.32, 0), (-0.22, 0.16), (-0.22, -0.16)]
            dog.set_xy([(x + c * u - s * v, y + s * u + c * v) for u, v in body])
        det = at(rec['detections'], t)
        for d in (det[1] if det else []):
            col = TYPE_COL.get(d['type'], '#777')
            o = dict(x=d['x'], y=d['y'], yaw_deg=math.degrees(d['yaw']))
            ew = d.get('ew') or 0.6
            a_, b_ = rect(o, 0, 0, -ew / 2, ew / 2)[0], rect(o, 0, 0, -ew / 2, ew / 2)[3]
            ln, = ax.plot([a_[0], b_[0]], [a_[1], b_[1]], color=col, lw=3.2 if d['confirmed']
                          else 1.6, ls='-' if d['confirmed'] else (0, (2, 1)), zorder=7,
                          solid_capstyle='butt')
            dyn.append(ln)
            ar = FancyArrow(d['x'] - 0.35 * math.cos(d['yaw']), d['y'] - 0.35 * math.sin(d['yaw']),
                            0.3 * math.cos(d['yaw']), 0.3 * math.sin(d['yaw']), width=0.025,
                            head_width=0.11, head_length=0.09, color=col, zorder=7)
            ax.add_patch(ar)
            dyn.append(ar)
            lab = d['type'].replace('_', ' ') + (' ✓' if d['crossed'] else '')
            if not d['confirmed']:
                lab += '?'
            tx = ax.text(d['x'] + 0.15, d['y'] + 0.15, lab, fontsize=7, color=col,
                         fontweight='bold', zorder=9,
                         bbox=dict(fc='white', ec='none', alpha=0.7, pad=0.6))
            dyn.append(tx)
        for st in rec['stagings']:
            if st['t'] <= t:
                m, = ax.plot(st['x'], st['y'], marker='*', ms=13, color=GAIT_COL.get(
                    st['gait'], '#333'), mec='black', mew=0.6, zorder=9)
                dyn.append(m)
        done = [e for e in scans if e[0] <= t]
        got = {e[1] for e in done if e[4] > 0}
        nil = {e[1] for e in done} - got
        for i, o in enumerate(sc.get('objectives', [])):
            col = GOT_COL if i in got else NIL_COL if i in nil else None
            m, = ax.plot(o['x'], o['y'], marker=OBJ_MARK.get(o['type'], 'D'), ms=8,
                         mfc=col or 'white', mec=col or '#888', mew=1.2, zorder=9)
            dyn.append(m)
        if done and t - done[-1][0] < 4.0:
            o = done[-1][2]
            ring, = ax.plot(o['x'], o['y'], marker='o', ms=20, mfc='none',
                            mec=GOT_COL if done[-1][4] > 0 else NIL_COL, mew=2.0, zorder=9)
            dyn.append(ring)
        ms = at(rec['mission'], t)
        cs = at(rec['states'], t)
        gait = pts[-1][4] if pts else ''
        line1 = f't = {t:5.1f} s   gait: {GAIT_NAME.get(gait, gait)}'
        line2 = f'mission:  {short_state(ms[1]) if ms else "starting up"}'
        line3 = f'crossing: {short_state(cs[1]) if cs else "-"}'
        if final:
            verdict = 'PASS' if rec['ok'] else 'FAIL'
            line1 = f'{verdict} in {rec["duration"]:.0f} s' + (
                f'   coverage {rec["coverage"]}' if rec.get('coverage') else '')
            probs = rec['problems'][:2]
            line2 = ('problem: ' + probs[0])[:86] if probs else 'all crossings on the spot, ' \
                'right gaits, no false detections'
            line3 = ('         ' + probs[1])[:86] if len(probs) > 1 else ''
        n_obj = len(sc.get('objectives', []))
        now_send = [e for e in sending if e[0] <= t < e[0] + 3.2]
        now_fail = [e for e in failed if e[0] <= t < e[0] + 3.0]
        pts_now = sum(e[4] for e in done)
        if now_send and not final:
            line4 = f'SCANNING {now_send[-1][1]}: holding still, sending image to the VLM server'
        elif now_fail and not final:
            line4 = f'scan failed: {now_fail[-1][1]} went out of view during the hold'
        elif done:
            te, _, o, nm, p, why = done[-1]
            line4 = (f'scanned: {len(got)}/{n_obj} scored, +{pts_now} pts   last: {nm} '
                     f'at {te:.0f} s ' + (f'+{p}' if p else f'({why})'))
        else:
            line4 = f'scanned: 0/{n_obj}'
        def row(i, e):
            te, _, o, nm, p, why = e
            return (f'{i + 1}. {nm:<11} {OBJ_NAME.get(o["type"], "room"):<8} '
                    f'({o["x"]:.1f},{o["y"]:.1f}) {te:3.0f} s ' + (f'+{p:<2} {why}' if p else ''))
        rows = ['Identified (scored):'] + [row(i, e) for i, e in enumerate(done) if e[4] > 0]
        if len(rows) == 1:
            rows.append('  none yet')
        scan_list.set_text('\n'.join(rows))
        miss = [row(i, e) + e[5].split(': ', 1)[1] for i, e in enumerate(done) if e[4] == 0]
        nil_list.set_text('Scanned, NOT counted in the score (why):\n' + '\n'.join(miss))
        nil_list.set_visible(bool(miss))
        hud.set_text(line1 + '\n' + line2 + '\n' + line3 + '\n' + line4)
        fig.canvas.draw()
        buf = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
        return buf

    def cam_img(cam, t, w, h):
        lst = cams[cam]
        i = bisect.bisect_right([c[0] for c in lst], t) - 1
        if i < 0:
            return np.full((h, w, 3), 30, np.uint8)
        im = Image.open(os.path.join(frames_dir, lst[i][1])).convert('RGB').resize((w, h))
        return np.asarray(im)

    def label(img, text):
        from PIL import ImageDraw
        im = Image.fromarray(img)
        dr = ImageDraw.Draw(im)
        dr.rectangle([0, 0, 8 * len(text) + 14, 22], fill=(0, 0, 0))
        dr.text((7, 5), text, fill=(255, 255, 255))
        return np.asarray(im)

    mapH = int(H * DPI)
    camW = int(mapH * 16 / 9 / 2) // 2 * 2
    camH = mapH // 2

    def frame(t, final=False):
        m = draw(t, final)
        right = np.vstack([label(cam_img('chase', t, camW, camH), 'Gazebo: chase camera'),
                           label(cam_img('overview', t, camW, mapH - camH),
                                 'Gazebo: overview camera')])
        return np.hstack([m, right])

    times = list(np.arange(t_start, t_end, STEP)) + [t_end]
    first = frame(times[0])
    Hh, Ww = first.shape[:2]
    Ww2 = Ww // 2 * 2
    mp4 = out_prefix + '.mp4'
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt',
                           'rgb24', '-s', f'{Ww2}x{Hh}', '-r', str(FPS), '-i', '-', '-c:v',
                           'libx264', '-pix_fmt', 'yuv420p', '-crf', '26', '-preset', 'medium',
                           '-movflags', '+faststart', mp4], stdin=subprocess.PIPE)
    gif_frames = []
    for k, t in enumerate(times):
        f = frame(t) if k else first
        ff.stdin.write(f[:, :Ww2].tobytes())
        if k % 2 == 0:
            gif_frames.append(Image.fromarray(f).resize((Ww // 2, Hh // 2)))
    last = frame(t_end, final=True)
    for _ in range(FPS * 3):
        ff.stdin.write(last[:, :Ww2].tobytes())
    ff.stdin.close()
    ff.wait()
    Image.fromarray(last).save(out_prefix + '_summary.png')
    gif_frames += [Image.fromarray(last).resize((Ww // 2, Hh // 2))] * 6
    gif_frames[0].save(out_prefix + '.gif', save_all=True, append_images=gif_frames[1:],
                       duration=200, loop=0, optimize=True)
    print(out_prefix, len(times), 'frames', rec['ok'], rec['problems'])


if __name__ == '__main__':
    main()
