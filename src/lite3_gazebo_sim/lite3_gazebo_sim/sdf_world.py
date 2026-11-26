"""Builds a Gazebo Fortress world (SDF) for a scenario: the obstacles, optional arena walls and the
Lite3 with a simulated Livox Mid-360 and Orbbec Gemini 335.

The obstacle geometry is the same as the heightfield in lite3_crossing_sim/world.py (which the
kinematic driver uses for foot heights and gait limits), so what the sensors see and what the
feet step on agree. Each obstacle is built in its own frame: x = crossing direction starting at
the entry face, y = left along the face, the model origin at the centre of the face on the floor.
"""

import math
import re

from lite3_crossing_sim.world import (CELL_SIDE, TROUGH_TOP, TROUGH_W, block_heights,
                                      trough_starts)
from lite3_crossing_sim.terrain_cells import NEW_CELLS, boxes as grid_cell_boxes
from lite3_obstacle_crossing.names import CELL_FILLS, thing_name

# Sensor mounts on base_link (x, y, z, pitch_down_deg). base_link is the body centre, 0.30 m
# above the feet. From the robot's live /tf_static (2026-11-06; fake_lite3's cam_mount matches).
# The LiDAR was upright here before: its lowest ray (-7 deg) never saw the floor under a
# curtain, so the cloth never looked hanging (3x6 round 14: three seeds stopped 0.7 m short).
GEMINI_MOUNT = (0.252, 0.0, 0.074, 20.0)   # on the head, looking down at the floor ahead
MID360_MOUNT = (0.187, 0.0, 0.125, 15.0)
# the dog's own front camera: level, low res (caven 2026-11-22/24), the drone aim's colour stream
FRONT_MOUNT = (0.28, 0.0, 0.03, 0.0)
FRONT = dict(hfov_deg=70.0, width=320, height=240, rate=5)
# drone target (caven 2026-11-24): grey/glowing ball 1.5 m across, centre 2 m up, 15 m out
BALL = dict(diameter=1.5, centre_z=2.0, distance=15.0, color='0.45 0.45 0.47 1')   # dome at the front of the back, tilted down

# Orbbec Gemini 335: 90 x 65 deg depth FOV, 0.26 m minimum range. Real stereo depth noise grows
# with range; a flat 6 mm is about right at 1-2 m where the detector works.
GEMINI = dict(hfov_deg=90.0, width=200, height=127, near=0.26, far=6.0, rate=10, noise=0.006)
# Livox Mid-360: 360 deg x (-7 .. +52 deg), ~200k points/s at 10 Hz, range precision ~2 cm.
# The real scan pattern is non-repetitive; a 1 deg grid gives about the same point density.
MID360 = dict(h_samples=360, v_samples=60, v_min_deg=-7.0, v_max_deg=52.0, near=0.1, far=40.0,
              rate=10, noise=0.01)
# Gemini 335 colour camera, same mount as the depth camera. The real one runs 640x480 at 30 Hz
# with fx = fy = 460.9; hfov = 2 atan(320 / 460.9). Gazebo renders the principal point at the
# image centre (real: cx 321.5, cy 241.7, 2 px off). color_compress publishes it as JPEG.
COLOR = dict(width=640, height=480, fx=460.9, near=0.1, far=30.0, rate=15)
COLOR['hfov'] = 2 * math.atan(COLOR['width'] / 2 / COLOR['fx'])

OSB = '0.80 0.62 0.38 1'
WALL_WOOD = '0.86 0.72 0.52 1'   # course walls are wooden boards (caven 2026-11-12), no grey walls
ALU = '0.78 0.80 0.82 1'


def _f(*v):
    return ' '.join(f'{x:.4f}' for x in v)


def _box(name, size, pose, color, collide=True):
    """A box visual (+ collision); pose = (x, y, z, roll, pitch, yaw) of the box centre."""
    geom = f'<geometry><box><size>{_f(*size)}</size></box></geometry>'
    mat = f'<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>'
    col = f'<collision name="{name}_c"><pose>{_f(*pose)}</pose>{geom}</collision>' if collide else ''
    return f'<visual name="{name}"><pose>{_f(*pose)}</pose>{geom}{mat}</visual>{col}'


def stairs_parts(width=0.80, base=0.0):
    """Aluminium platform: 15 cm step (18 deep), 25 cm top (14 deep), 15 cm step down (18 deep),
    thin handrail uprights at the corners of the top, raised by base. Matches World.add_stairs."""
    p = []
    b = base
    p.append(_box('step_up', (0.18, width, 0.15), (0.09, 0, b + 0.075, 0, 0, 0), ALU))
    p.append(_box('top', (0.14, width, 0.25), (0.25, 0, b + 0.125, 0, 0, 0), ALU))
    p.append(_box('step_down', (0.18, width, 0.15), (0.41, 0, b + 0.075, 0, 0, 0), ALU))
    i = 0
    for pu in (0.18, 0.30):
        for pv in (width / 2 + 0.03, -width / 2 - 0.03):
            p.append(_box(f'post{i}', (0.03, 0.03, 1.0), (pu + 0.015, pv, b + 0.5, 0, 0, 0), ALU))
            i += 1
    return ''.join(p)


def terrain_triangles_parts(width=1.6, depth=1.1, ramp_deg=15.0):
    """OSB box: 10 cm base/rim (3 cm deep), right half a 20 cm ledge, left half a ramp up from rim
    height to the middle and back down, 60 cm side walls. Matches World.add_terrain_triangles."""
    rim, wall = 0.03, 0.03
    t = math.radians(ramp_deg)
    p = [_box('base', (depth, width, 0.10), (depth / 2, 0, 0.05, 0, 0, 0), OSB)]
    core_w = width / 2 - wall
    p.append(_box('ledge', (depth - 2 * rim, core_w, 0.20), (depth / 2, -core_w / 2, 0.10, 0, 0, 0),
                  OSB))
    # Two ramp slabs: top surfaces follow 0.10 + tan(t) * distance from the nearer rim.
    run = depth / 2 - rim
    length = run / math.cos(t)
    thick = 0.08
    for name, sign in (('ramp_up', 1.0), ('ramp_down', -1.0)):
        u_mid = rim + run / 2 if sign > 0 else depth - rim - run / 2
        z_top = 0.10 + math.tan(t) * run / 2
        # surface normal (rising along +u for the first ramp, along -u for the second)
        nx, nz = -sign * math.sin(t), math.cos(t)
        cx, cz = u_mid - nx * thick / 2, z_top - nz * thick / 2
        p.append(_box(name, (length, core_w, thick), (cx, core_w / 2, cz, 0, -sign * t, 0), OSB))
    for name, sign in (('wall_left', 1.0), ('wall_right', -1.0)):
        p.append(_box(name, (depth, wall, 0.60), (depth / 2, sign * (width / 2 - wall / 2), 0.30,
                                                   0, 0, 0), OSB))
    return ''.join(p)


def terrain_cell_parts(fill='slats', width=1.9, depth=1.1):
    """Booklet uneven-terrain cell. Matches World.add_terrain_cell."""
    base, slat_h, slat_w, side = 0.06, 0.045, 0.09, 0.02
    p = [_box('floor', (depth, width, base), (depth / 2, 0, base / 2, 0, 0, 0), OSB)]
    if fill == 'slats':
        for k in range(int((depth - 0.2) / 0.30)):
            u0 = 0.2 + 0.30 * k
            p.append(_box(f'slat{k}', (slat_w, width - 2 * side, slat_h),
                          (u0 + slat_w / 2, 0, base + slat_h / 2, 0, 0, 0), OSB))
    elif fill == 'pipe':
        r = 0.055
        p.append(f'<visual name="pipe"><pose>{_f(depth / 2, 0, base + r, math.pi / 2, 0, 0)}</pose>'
                 f'<geometry><cylinder><radius>{r}</radius><length>{width - 2 * side:.3f}</length>'
                 f'</cylinder></geometry><material><ambient>0.95 0.95 0.95 1</ambient>'
                 f'<diffuse>0.95 0.95 0.95 1</diffuse></material></visual>')
    elif fill == 'diag':
        p.append(_box('mat', (depth - 0.04, width - 2 * side, 0.01),
                      (depth / 2, 0, base + 0.005, 0, 0, 0), '0.85 0.82 0.7 1'))
        # slats along u - v = const (45 deg), clipped to the cell by their length
        for k in range(-6, 7):
            w = 0.35 * k
            # line u - v = w*sqrt(2): points (u, v) = (t + w/sqrt2, t - w/sqrt2)
            ts = []
            for t in [x * 0.01 for x in range(-300, 300)]:
                u, v = t + w / math.sqrt(2), t - w / math.sqrt(2)
                if 0.15 < u < depth - 0.15 and abs(v) < width / 2 - side:
                    ts.append(t)
            if len(ts) < 10:
                continue
            t0, t1 = ts[0], ts[-1]
            tm, length = (t0 + t1) / 2, (t1 - t0)
            p.append(_box(f'dslat{k + 6}', (length, 0.09 * math.sqrt(2) / math.sqrt(2), slat_h),
                          (tm + w / math.sqrt(2), tm - w / math.sqrt(2), base + 0.01 + slat_h / 2,
                           0, 0, math.pi / 4), OSB))
    for name, sgn in (('side_l', 1.0), ('side_r', -1.0)):
        p.append(_box(name, (depth, side, 0.40), (depth / 2, sgn * (width / 2 - side / 2), 0.20,
                                                   0, 0, 0), OSB))
    return ''.join(p)


def _cell_walls(width, depth, height=0.45):
    return ''.join(_box(name, (depth, CELL_SIDE, height),
                        (depth / 2, sgn * (width / 2 - CELL_SIDE / 2), height / 2, 0, 0, 0), OSB)
                   for name, sgn in (('side_l', 1.0), ('side_r', -1.0)))


def terrain_blocks_parts(width=1.1, depth=1.1, seed=0, empty=0.3, heights=(0.09, 0.19)):
    """The lab's block cell. Matches World.add_terrain_blocks (same heights for the same seed)."""
    h, pu, pv = block_heights(seed, width, depth, empty, heights)
    p = []
    for i in range(h.shape[0]):
        for j in range(h.shape[1]):
            if h[i, j] <= 0.0:
                continue
            v = -width / 2 + CELL_SIDE + (j + 0.5) * pv
            p.append(_box(f'block_{i}_{j}', (pu - 0.004, pv - 0.004, h[i, j]),
                          ((i + 0.5) * pu, v, h[i, j] / 2, 0, 0, 0), OSB))
    return ''.join(p) + _cell_walls(width, depth)


def terrain_troughs_parts(width=1.1, depth=1.1):
    """The lab's trough cell. Matches World.add_terrain_troughs: the frame and slats are boxes
    10 cm high, the troughs are the gaps between them (down to the floor)."""
    inner = width - 2 * CELL_SIDE
    trough_len = width - 2 * CELL_SIDE - 0.06            # the frame's sides are 3 cm
    edges = [0.0]
    for u0 in trough_starts(depth):
        edges += [u0, u0 + TROUGH_W]
    edges.append(depth)
    p = []
    for k in range(0, len(edges), 2):                    # solid strips between the troughs
        u0, u1 = edges[k], edges[k + 1]
        if u1 - u0 > 1e-3:
            p.append(_box(f'slat{k // 2}', (u1 - u0, inner, TROUGH_TOP),
                          ((u0 + u1) / 2, 0, TROUGH_TOP / 2, 0, 0, 0), OSB))
    side = (inner - trough_len) / 2
    for name, sgn in (('frame_l', 1.0), ('frame_r', -1.0)):
        p.append(_box(name, (depth, side, TROUGH_TOP),
                      (depth / 2, sgn * (inner / 2 - side / 2), TROUGH_TOP / 2, 0, 0, 0), OSB))
    return ''.join(p) + _cell_walls(width, depth)


CLOTH = '0.93 0.88 0.78 1'
WOOD = '0.85 0.72 0.50 1'


def platform_parts(size=1.0, height=0.10):
    """Flat wooden platform over a whole cell; model origin = the cell centre."""
    return _box('top', (size, size, height), (0, 0, height / 2, 0, 0, 0), OSB)


def curtain_parts(gap=1.0, post=0.07, bottom=0.45, top=1.25):
    """Two wooden posts at the doorway sides, a rod and two cloth panels hanging from it down to
    `bottom` (booklet photo). Model origin: the doorway centre; x = crossing direction."""
    p = []
    for name, sgn in (('post_l', 1.0), ('post_r', -1.0)):
        p.append(_box(name, (post, post, 1.4), (0, sgn * (gap / 2 - post / 2), 0.7, 0, 0, 0), WOOD))
    p.append(_box('rod', (0.02, gap, 0.02), (0, 0, top + 0.02, 0, 0, 0), '0.1 0.1 0.1 1'))
    half = (gap - 2 * post) / 2
    for name, sgn in (('cloth_l', 1.0), ('cloth_r', -1.0)):
        p.append(_box(name, (0.01, half - 0.005, top - bottom),
                      (0, sgn * half / 2, (top + bottom) / 2, 0, 0, 0), CLOTH, collide=False))
    return ''.join(p)


# board walls (caven 2026-11-12, photo of the course and the samplelayout_inside bag): OSB boards
# about 1 m long with a joint gap between boards, two handle slots near the top and a short
# upright slot near each end. The bag shows LiDAR rays passing through all three: handle slots
# at 0.47-0.50 m, the upright slots at 0.25-0.35 m, and joints over the full height.
BOARD_LEN = 1.0
BOARD_GAP = 0.015
HANDLE = (0.15, 0.04, 0.07)       # width, height, centre below the top
HANDLE_AT = (0.2, 0.8)            # along the board, as a share of its length
SLOT = (0.03, 0.12, 0.06)         # width, height (centred at half height), centre from the end


def board_holes(length, h):
    """[(u0, u1, z0, z1)] holes in one board, u from its start."""
    hw, hh, hd = HANDLE
    sw, sh, sd = SLOT
    out = [(f * length - hw / 2, f * length + hw / 2, h - hd - hh / 2, h - hd + hh / 2)
           for f in HANDLE_AT]
    out += [(c - sw / 2, c + sw / 2, h / 2 - sh / 2, h / 2 + sh / 2) for c in (sd, length - sd)]
    return out


def board_boxes(length, h, holes):
    """Boxes (u0, u1, z0, z1) covering the board [0, length] x [0, h] except the holes."""
    zs = sorted({0.0, h} | {z for hl in holes for z in hl[2:]})
    out = []
    for z0, z1 in zip(zs, zs[1:]):
        cut = sorted((a, b) for a, b, c, d in holes if c < z1 - 1e-9 and d > z0 + 1e-9)
        u = 0.0
        for a, b in cut + [(length, length)]:
            if a > u + 1e-9:
                out.append((u, a, z0, z1))
            u = max(u, b)
    return out


def wall_model(i, o):
    x1, y1, x2, y2 = o['x1'], o['y1'], o['x2'], o['y2']
    h, t = o.get('height', 0.6), o.get('thick', 0.05)
    n = math.hypot(x2 - x1, y2 - y1)
    yaw = math.atan2(y2 - y1, x2 - x1)
    if o.get('boards') and n >= 0.5:      # short stubs (beside the stairs) stay one piece
        nb = max(1, round(n / BOARD_LEN))
        pitch = n / nb
        L = pitch - BOARD_GAP
        parts = []
        for k in range(nb):
            u0 = -n / 2 + k * pitch + BOARD_GAP / 2
            for j, (a, b, z0, z1) in enumerate(board_boxes(L, h, board_holes(L, h))):
                parts.append(_box(f'b{k}_{j}', (b - a, t, z1 - z0),
                                  (u0 + (a + b) / 2, 0, (z0 + z1) / 2, 0, 0, 0), WALL_WOOD))
        box = ''.join(parts)
    else:
        box = _box('w', (n + t, t, h), (0, 0, h / 2, 0, 0, 0), WALL_WOOD)
    return (f'<model name="wall_{i}"><static>true</static>'
            f'<pose>{_f((x1 + x2) / 2, (y1 + y2) / 2, 0, 0, 0, yaw)}</pose>'
            f'<link name="link">{box}</link></model>')


def grid_cell_parts(kind, width=1.1, depth=1.1, seed=0):
    """A made-up cell of terrain_cells.NEW_CELLS. Matches World.add_grid_cell."""
    out = []
    for name, size, (cu, cv, cz) in grid_cell_boxes(kind, width, depth, seed):
        tone = OSB if name.startswith(('floor', 'side')) else '0.70 0.55 0.35 1'
        out.append(_box(name, size, (cu, cv, cz, 0, 0, 0), tone))
    return ''.join(out)


def objective_model(i, o):
    """A QR code (15 cm square, black on white) or a scene poster (40 x 30 cm) on a wall, 25-55 cm
    up (or centred at the optional z), facing yaw_deg. Visual only: nothing to walk into."""
    if o['type'].startswith('room_'):
        return ''                 # a room is scanned at its props (room_model), nothing to hang
    yaw = math.radians(o.get('yaw_deg', 0.0))
    if o['type'] == 'qr_code':
        # 15 cm card, 12 cm code (TA, 2026-11-13: QR codes 10-15 cm square)
        parts = (_box('card', (0.01, 0.15, 0.15), (0.0, 0, 0.40, 0, 0, 0), '1 1 1 1', False)
                 + ''.join(_box(f'px{k}', (0.004, 0.04, 0.04),
                                (0.007, -0.04 + 0.04 * (k % 3), 0.36 + 0.04 * (k // 3), 0, 0, 0),
                                '0 0 0 1', False) for k in (0, 2, 4, 6, 8)))
    else:
        # a person on an orange poster: blue body, skin-coloured face (seen by the colour camera)
        parts = (_box('poster', (0.01, 0.40, 0.30), (0.0, 0, 0.40, 0, 0, 0), '0.95 0.55 0.10 1',
                      False)
                 + _box('figure', (0.004, 0.10, 0.15), (0.007, 0, 0.365, 0, 0, 0), '0.2 0.2 0.6 1',
                        False)
                 + _box('face', (0.004, 0.07, 0.07), (0.007, 0, 0.48, 0, 0, 0),
                        '0.87 0.67 0.53 1', False))
    return (f'<model name="{o["type"]}_{i}"><static>true</static>'
            f'<pose>{_f(o["x"], o["y"], o.get("z", 0.40) - 0.40, 0, 0, yaw)}</pose>'
            f'<link name="link">{parts}</link>'
            f'</model>')


def room_model(i, r):
    """A scene room (rooms.py) in a dead-end cell: its props against the back wall, solid (the
    LiDAR and the costmap see them). Named <room type>_<i>, e.g. room_kitchen_0."""
    from .rooms import ROOMS
    base = r.get('base', 0.10)
    parts = ''.join(_box(name, size, (u, v, base + z, 0, 0, 0), colour)
                    for name, size, (u, v, z), colour in ROOMS[r['type']])
    return (f'<model name="{r["type"]}_{i}"><static>true</static>'
            f'<pose>{_f(r["x"], r["y"], 0, 0, 0, math.radians(r.get("yaw_deg", 0.0)))}</pose>'
            f'<link name="link">{parts}</link></model>')


SIDE_PARTS = {'left': ('side_l', 'wall_left'), 'right': ('side_r', 'wall_right')}


def obstacle_model(i, o):
    """One obstacle as an SDF model named <thing>_<i> (docs/NAMING.md), e.g. terrain_troughs_3."""
    kind = thing_name(o)
    fills = {v: k for k, v in CELL_FILLS.items()}
    if kind == 'wall':
        return wall_model(i, o)
    if kind in fills:
        parts = terrain_cell_parts(fills[kind], o.get('width', 1.9), o.get('depth', 1.1))
    elif kind == 'terrain_blocks':
        parts = terrain_blocks_parts(o.get('width', 1.1), o.get('depth', 1.1), o.get('seed', 0),
                                     o.get('empty', 0.3), tuple(o.get('heights', (0.09, 0.19))))
    elif kind == 'terrain_troughs':
        parts = terrain_troughs_parts(o.get('width', 1.1), o.get('depth', 1.1))
    elif kind in NEW_CELLS:
        parts = grid_cell_parts(kind, o.get('width', 1.1), o.get('depth', 1.1), o.get('seed', 0))
    elif kind == 'curtain':
        parts = curtain_parts(o.get('gap', 1.0), bottom=o.get('bottom', 0.45),
                              top=o.get('top', 1.25))
    elif kind == 'floor_platform':
        parts = platform_parts(o.get('size', 1.0), o.get('height', 0.10))
    elif kind == 'terrain_triangles':
        parts = terrain_triangles_parts(o.get('width', 1.6), o.get('depth', 1.1))
    else:
        parts = stairs_parts(base=o.get('base', 0.0))
    for side in o.get('open_sides', ()):
        # a terrain cell in a 90 deg turn: no side wall where the way goes on
        for name in SIDE_PARTS[side]:
            parts = re.sub(rf'<visual name="{name}">.*?</visual>(<collision name="{name}_c">'
                           r'.*?</collision>)?', '', parts)
    yaw = math.radians(o.get('yaw_deg', 0.0))
    return (f'<model name="{kind}_{i}"><static>true</static><pose>{_f(o["x"], o["y"], 0, 0, 0, yaw)}'
            f'</pose><link name="link">{parts}</link></model>')


def arena_model(arena):
    """arena = {xmin, xmax, ymin, ymax, height}: four thin walls around the course."""
    if not arena:
        return ''
    x0, x1, y0, y1 = arena['xmin'], arena['xmax'], arena['ymin'], arena['ymax']
    h, t = arena.get('height', 0.6), 0.05
    cx, cy, lx, ly = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    walls = [
        _box('north', (lx + 2 * t, t, h), (cx, y1 + t / 2, h / 2, 0, 0, 0), WALL_WOOD),
        _box('south', (lx + 2 * t, t, h), (cx, y0 - t / 2, h / 2, 0, 0, 0), WALL_WOOD),
        _box('east', (t, ly, h), (x1 + t / 2, cy, h / 2, 0, 0, 0), WALL_WOOD),
        _box('west', (t, ly, h), (x0 - t / 2, cy, h / 2, 0, 0, 0), WALL_WOOD),
    ]
    return f'<model name="arena"><static>true</static><link name="link">{"".join(walls)}</link></model>'


def lite3_model(start, body_height=0.30, color_camera=True):
    """Lite3 body (visual only, no collisions, no gravity: it is moved by the KinematicPose plugin)
    with the two sensors. Robot visuals carry visibility flag 0x2 and the sensors only see 0x1,
    so the dog does not see its own legs (the real drivers need a self-filter for that)."""
    x, y, yaw_deg = start
    grey, dark = '0.25 0.25 0.28 1', '0.1 0.1 0.1 1'

    def vis(name, size, pose, color):
        return (f'<visual name="{name}"><pose>{_f(*pose)}</pose><geometry><box><size>{_f(*size)}'
                f'</size></box></geometry><material><ambient>{color}</ambient><diffuse>{color}'
                f'</diffuse></material><visibility_flags>2</visibility_flags></visual>')

    body = [vis('trunk', (0.44, 0.22, 0.11), (0, 0, 0, 0, 0, 0), grey),
            vis('head', (0.08, 0.16, 0.08), (0.26, 0, 0.03, 0, 0, 0), dark),
            vis('dome', (0.08, 0.08, 0.07), (MID360_MOUNT[0], 0, 0.09, 0, 0, 0), dark)]
    for i, (fx, fy) in enumerate([(0.24, 0.13), (0.24, -0.13), (-0.24, 0.13), (-0.24, -0.13)]):
        body.append(vis(f'thigh{i}', (0.04, 0.04, 0.16), (fx - 0.03, fy, -0.09, 0, 0.35, 0), dark))
        body.append(vis(f'shin{i}', (0.03, 0.03, 0.17), (fx, fy, -0.22, 0, -0.35, 0), dark))

    gx, gy, gz, gp = GEMINI_MOUNT
    g = GEMINI
    gemini = (
        f'<sensor name="gemini" type="depth_camera"><pose>{_f(gx, gy, gz, 0, math.radians(gp), 0)}'
        f'</pose><topic>lite3/gemini</topic><update_rate>{g["rate"]}</update_rate>'
        f'<camera><horizontal_fov>{math.radians(g["hfov_deg"]):.4f}</horizontal_fov>'
        f'<image><width>{g["width"]}</width><height>{g["height"]}</height><format>R_FLOAT32</format>'
        f'</image><clip><near>{g["near"]}</near><far>{g["far"]}</far></clip>'
        f'<noise><type>gaussian</type><mean>0</mean><stddev>{g["noise"]}</stddev></noise>'
        f'<visibility_mask>1</visibility_mask></camera></sensor>')
    c = COLOR
    color = (
        f'<sensor name="color" type="camera"><pose>{_f(gx, gy, gz, 0, math.radians(gp), 0)}'
        f'</pose><topic>lite3/color/image</topic><update_rate>{c["rate"]}</update_rate>'
        f'<camera><horizontal_fov>{c["hfov"]:.4f}</horizontal_fov>'
        f'<image><width>{c["width"]}</width><height>{c["height"]}</height><format>R8G8B8</format>'
        f'</image><clip><near>{c["near"]}</near><far>{c["far"]}</far></clip>'
        f'<visibility_mask>1</visibility_mask></camera></sensor>') if color_camera else ''
    lx, ly, lz, lp = MID360_MOUNT
    m = MID360
    mid360 = (
        f'<sensor name="mid360" type="gpu_lidar"><pose>{_f(lx, ly, lz, 0, math.radians(lp), 0)}'
        f'</pose>'
        f'<topic>lite3/mid360</topic><update_rate>{m["rate"]}</update_rate><lidar><scan>'
        f'<horizontal><samples>{m["h_samples"]}</samples><resolution>1</resolution>'
        f'<min_angle>{-math.pi:.5f}</min_angle><max_angle>{math.pi:.5f}</max_angle></horizontal>'
        f'<vertical><samples>{m["v_samples"]}</samples><resolution>1</resolution>'
        f'<min_angle>{math.radians(m["v_min_deg"]):.5f}</min_angle>'
        f'<max_angle>{math.radians(m["v_max_deg"]):.5f}</max_angle></vertical></scan>'
        f'<range><min>{m["near"]}</min><max>{m["far"]}</max><resolution>0.01</resolution></range>'
        f'<noise><type>gaussian</type><mean>0</mean><stddev>{m["noise"]}</stddev></noise>'
        f'<visibility_mask>1</visibility_mask></lidar></sensor>')
    fx_, fy_, fz_, fp_ = FRONT_MOUNT
    front = (
        f'<sensor name="front_cam" type="camera"><pose>{_f(fx_, fy_, fz_, 0, math.radians(fp_), 0)}'
        f'</pose><topic>lite3/front_cam</topic><update_rate>{FRONT["rate"]}</update_rate>'
        f'<camera><horizontal_fov>{math.radians(FRONT["hfov_deg"]):.4f}</horizontal_fov>'
        f'<image><width>{FRONT["width"]}</width><height>{FRONT["height"]}</height>'
        f'<format>R8G8B8</format></image><clip><near>0.1</near><far>60</far></clip>'
        f'<visibility_mask>1</visibility_mask></camera></sensor>')
    return (
        f'<model name="lite3"><pose>{_f(x, y, body_height, 0, 0, math.radians(yaw_deg))}</pose>'
        f'<link name="base_link"><gravity>false</gravity><inertial><mass>12</mass><inertia>'
        f'<ixx>0.1</ixx><iyy>0.3</iyy><izz>0.3</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>'
        f'</inertial>{"".join(body)}{gemini}{color}{mid360}{front}</link>'
        f'<plugin filename="lite3_kinematic_pose" name="lite3_gazebo_sim::KinematicPose">'
        f'<topic>/model/lite3/set_pose</topic></plugin></model>')


def drone_target(scenario):
    """(x, y, z) of the drone target ball: BALL['distance'] m out from the final cell, through
    the exit (arena_info.exit), or scenario['drone_target'] if given; None without either."""
    if scenario.get('drone_target'):
        return tuple(float(v) for v in scenario['drone_target'])
    info = scenario.get('arena_info') or {}
    ex = info.get('exit')
    if not ex:
        return None
    cell = float(info.get('cell', 1.02))
    W, H = info.get('cols', 0) * cell, info.get('rows', 0) * cell
    x, y = float(ex[0]), float(ex[1])
    # outward from the side the exit is on; the final cell's centre is ~1 m back inside
    if y >= H - 0.01:
        d = (0.0, 1.0)
    elif y <= 0.01:
        d = (0.0, -1.0)
    elif x >= W - 0.01:
        d = (1.0, 0.0)
    else:
        d = (-1.0, 0.0)
    fx, fy = x - d[0] * 1.0, y - d[1] * 1.0
    return (fx + d[0] * BALL['distance'], fy + d[1] * BALL['distance'], BALL['centre_z'])


def ball_model(p):
    if p is None:
        return ''
    r = BALL['diameter'] / 2
    c = BALL['color']
    return (f'<model name="drone_target"><static>true</static><pose>{_f(*p, 0, 0, 0)}</pose>'
            f'<link name="link"><visual name="v"><geometry><sphere><radius>{r}</radius></sphere>'
            f'</geometry><material><ambient>{c}</ambient><diffuse>{c}</diffuse>'
            f'<emissive>0.15 0.15 0.15 1</emissive></material></visual></link></model>')


def build_world_sdf(scenario, color_camera=True):
    """SDF text for a scenario dict (keys: world, start, optional arena). color_camera=False
    leaves out the 640x480 colour camera (saves the render)."""
    world = scenario['world']
    ball = drone_target(scenario)
    if ball is not None:
        # the open field between the launch box and the ball: the hall wall the sim puts on
        # that side (for the LiDAR to hit) is lowered to 0.2 m so the level front camera
        # sees the whole ball over it (it hid the lower half at 0.55 m)
        info = scenario.get('arena_info') or {}
        ex = info.get('exit') or [0, 0]
        H = info.get('rows', 0) * info.get('cell', 1.02)
        W = info.get('cols', 0) * info.get('cell', 1.02)
        def beyond(o):
            if o.get('type') != 'wall':
                return False
            ys, xs = (o['y1'], o['y2']), (o['x1'], o['x2'])
            return (ex[1] >= H - 0.01 and min(ys) > H + 1.2) or \
                (ex[1] <= 0.01 and max(ys) < -1.2) or \
                (ex[0] >= W - 0.01 and min(xs) > W + 1.2) or \
                (ex[0] <= 0.01 and max(xs) < -1.2)
        world = [dict(o, height=min(o.get('height', 0.6), 0.2)) if beyond(o) else o
                 for o in world]
    obstacles = ''.join(obstacle_model(i, o) for i, o in enumerate(world))
    obstacles += ''.join(objective_model(i, o)
                         for i, o in enumerate(scenario.get('objectives', [])))
    obstacles += ''.join(room_model(i, r) for i, r in enumerate(scenario.get('rooms', [])))
    return f'''<?xml version="1.0"?>
<sdf version="1.8">
<world name="course">
  <physics name="kinematic" type="ignored"><max_step_size>0.01</max_step_size>
    <real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
  <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
    <render_engine>ogre2</render_engine></plugin>
  <plugin filename="ignition-gazebo-scene-broadcaster-system"
          name="ignition::gazebo::systems::SceneBroadcaster"/>
  <plugin filename="ignition-gazebo-user-commands-system"
          name="ignition::gazebo::systems::UserCommands"/>
  <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.97 0.97 0.97 1</background></scene>
  <light type="directional" name="sun"><cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
    <diffuse>0.9 0.9 0.9 1</diffuse><direction>-0.4 0.2 -0.9</direction></light>
  <model name="floor"><static>true</static><link name="link">
    <collision name="c"><geometry><plane><normal>0 0 1</normal><size>80 80</size></plane></geometry></collision>
    <visual name="v"><geometry><plane><normal>0 0 1</normal><size>80 80</size></plane></geometry>
      <material><ambient>0.85 0.85 0.85 1</ambient><diffuse>0.85 0.85 0.85 1</diffuse></material></visual>
  </link></model>
  {arena_model(scenario.get('arena'))}
  {obstacles}
  {ball_model(ball)}
  {lite3_model(scenario['start'], color_camera=color_camera)}
</world>
</sdf>
'''
