"""Heightfield world with the challenge obstacles, plus a depth-camera raycaster.

Dimensions follow notes/obstacles.md (caven's measurements, 2026-10-29 and 2026-11-03). Each
obstacle is built in its own frame: x = crossing direction starting at the face, y = left along
the face. Obstacles are named as in docs/NAMING.md (lite3_obstacle_crossing.names).
"""

import math

import numpy as np

from lite3_obstacle_crossing.names import CELL_FILLS

CELL_SIDE = 0.02                 # side wall thickness of the lab cells
BLOCK = 0.1375                   # block pitch: 8 blocks across a 1.1 m cell (~13 cm tops)
TROUGH_TOP, TROUGH_W, TROUGH_SLAT = 0.10, 0.17, 0.06


def block_heights(seed, width=1.1, depth=1.1, empty=0.3, heights=(0.09, 0.19)):
    """Heights of a block cell, rows along the crossing direction. Same seed, same cell (Gazebo
    model and heightfield agree). Returns (heights, pitch along, pitch across)."""
    rows = max(1, int(round(depth / BLOCK)))
    cols = max(1, int(round((width - 2 * CELL_SIDE) / BLOCK)))
    rng = np.random.default_rng(seed)
    lo, hi = heights
    h = np.zeros((rows, cols))
    for i in range(rows):
        for j in range(cols):
            if i == 0 and j == 0:
                h[i, j] = float(np.clip(0.14, lo, hi))
                continue
            ref = h[i, j - 1] if j else h[i - 1, j]
            d = rng.uniform(0.025, min(0.10, hi - lo)) * rng.choice([-1, 1])
            if not lo <= ref + d <= hi:
                d = -d
            h[i, j] = np.clip(ref + d, lo, hi)
    gaps = np.random.default_rng(100 + seed).random(h.shape) < empty
    gaps[0] = False                  # the front row is whole (as in the 2026-11-05 bags)
    h[gaps] = 0.0
    return h, depth / rows, (width - 2 * CELL_SIDE) / cols


def trough_starts(depth=1.1):
    """Where each trough starts along the crossing direction: as many 17 cm troughs with 6 cm
    slats as fit, centred in the cell (4 in a 1.1 m cell)."""
    pitch = TROUGH_W + TROUGH_SLAT
    n = max(1, int((depth - TROUGH_SLAT) // pitch))
    u0 = (depth - (n * pitch - TROUGH_SLAT)) / 2
    return [u0 + k * pitch for k in range(n)]


class World:

    def __init__(self, xmin=-8.0, xmax=10.0, ymin=-8.0, ymax=8.0, res=0.01):
        self.xmin, self.ymin, self.res = xmin, ymin, res
        self.nx = int(round((xmax - xmin) / res))
        self.ny = int(round((ymax - ymin) / res))
        self.h = np.zeros((self.nx, self.ny), dtype=np.float32)
        self.xmax, self.ymax = xmax, ymax
        self.obstacles = []    # (name, face_x, face_y, yaw) for test checks
        gx = xmin + (np.arange(self.nx) + 0.5) * res
        gy = ymin + (np.arange(self.ny) + 0.5) * res
        self.gx, self.gy = np.meshgrid(gx, gy, indexing='ij')
        self.wall = None       # bool mask of the course's wall boards, set by add_wall
        self.bar = None        # bool mask of narrow bars a foot steps over (the real pipe)

    def is_wall(self, x, y):
        """On a wall board: a collision for the body at any height. From a raised cell or the
        stairs top a 55 cm board is only 20-30 cm up, and the heightfield let the dog walk
        over it like a step (4x6b_boards fresh check, round 144 seed 526)."""
        if self.wall is None:
            return np.zeros(np.shape(x), dtype=bool)
        i = np.floor((np.asarray(x) - self.xmin) / self.res).astype(int)
        j = np.floor((np.asarray(y) - self.ymin) / self.res).astype(int)
        inside = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        return inside & self.wall[np.clip(i, 0, self.nx - 1), np.clip(j, 0, self.ny - 1)]

    def on_bar(self, x, y):
        """On a narrow bar the legs step over (the real pipe): the body pitches over it for a
        moment, which the real dog rides out (caven 23 Nov: it gets over the 34 cm pipe)."""
        if self.bar is None:
            return np.zeros(np.shape(x), dtype=bool)
        i = np.floor((np.asarray(x) - self.xmin) / self.res).astype(int)
        j = np.floor((np.asarray(y) - self.ymin) / self.res).astype(int)
        inside = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        return inside & self.bar[np.clip(i, 0, self.nx - 1), np.clip(j, 0, self.ny - 1)]

    def height(self, x, y):
        """Terrain height; flat floor (0) outside the grid."""
        i = np.floor((np.asarray(x) - self.xmin) / self.res).astype(int)
        j = np.floor((np.asarray(y) - self.ymin) / self.res).astype(int)
        inside = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        return np.where(inside, self.h[np.clip(i, 0, self.nx - 1), np.clip(j, 0, self.ny - 1)], 0.0)

    def _local(self, fx, fy, yaw):
        dx, dy = self.gx - fx, self.gy - fy
        c, s = math.cos(yaw), math.sin(yaw)
        return c * dx + s * dy, -s * dx + c * dy

    def add_field(self, fx, fy, yaw, func):
        """func(u, v) -> height (nan where nothing) in the obstacle frame. With open_sides set
        (width, signs), the cell's side wall on those sides (+1 left, -1 right) is left out: the
        surface just inside runs on to the edge (a terrain cell in a 90 deg turn)."""
        u, v = self._local(fx, fy, yaw)
        if getattr(self, 'open_sides', None):
            width, signs = self.open_sides
            lim = width / 2 - 0.065
            vv = v.copy()
            for sg in signs:
                m = (sg * v > lim) & (sg * v <= width / 2)
                vv[m] = sg * lim
            v = vv
        val = func(u, v)
        lift = getattr(self, 'lift', 0.0)
        if lift:
            # a terrain tile on an OSB box this high (real test mazes, caven 2026-11-22: the
            # tiles are a ~20 cm step up from the floor): everything in it stands on the box
            val = val + lift
        self.h = np.where(np.isnan(val), self.h, np.maximum(self.h, val)).astype(np.float32)

    def add_stairs(self, fx, fy, yaw, width=0.80, base=0.0):
        """Aluminium platform: 15 cm step (18 deep), 25 cm top (14 deep), 15 cm step down (18 deep),
        with thin handrail uprights at the corners of the top. base: standing on a platform that
        high (the course base, so its steps measure 15 cm from the flat cells either side)."""
        def f(u, v):
            out = np.full(u.shape, np.nan)
            inside = np.abs(v) <= width / 2
            out[inside & (u >= 0) & (u < 0.18)] = 0.15 + base
            out[inside & (u >= 0.18) & (u < 0.32)] = 0.25 + base
            out[inside & (u >= 0.32) & (u < 0.50)] = 0.15 + base
            for pu in (0.18, 0.30):
                for pv in (width / 2 + 0.03, -width / 2 - 0.03):
                    post = (np.abs(u - pu - 0.015) < 0.015) & (np.abs(v - pv) < 0.015)
                    out[post] = 0.80 + base     # real handrails read 0.70-0.84 (22 Nov)
            return out
        self.add_field(fx, fy, yaw, f)
        self.obstacles.append(('stairs', fx, fy, yaw))

    def add_terrain_triangles(self, fx, fy, yaw, width=1.6, depth=1.1, ramp_deg=15.0):
        """OSB box: 60 cm side walls, 10 cm rim (3 cm deep) all round. Right half is a 20 cm
        ledge (a 20 cm step from outside, too high). Left half is a ramp starting at rim
        height, going up at ramp_deg to the middle and back down."""
        t = math.tan(math.radians(ramp_deg))
        rim, wall = 0.03, 0.03

        def f(u, v):
            out = np.full(u.shape, np.nan)
            inside = (u >= 0) & (u <= depth) & (np.abs(v) <= width / 2)
            out[inside] = 0.10                                     # rim / base
            core = inside & (u >= rim) & (u <= depth - rim) & (np.abs(v) <= width / 2 - wall)
            right = core & (v < 0)
            out[right] = 0.20
            left = core & (v >= 0)
            ramp = 0.10 + t * np.minimum(u - rim, depth - rim - u)
            out[left] = ramp[left]
            walls = inside & (np.abs(v) > width / 2 - wall)
            # the side walls stay 60 cm above the floor on a box tile (lift): 70 cm read as a
            # stairs handrail (rail height 0.64, 22 Nov)
            out[walls] = 0.60 - getattr(self, 'lift', 0.0)
            return out
        self.add_field(fx, fy, yaw, f)
        self.obstacles.append(('terrain_triangles', fx, fy, yaw))


    # ---- arena parts (booklet layout): walls, terrain cells, curtains -----------------------
    def add_wall(self, x1, y1, x2, y2, height=0.6, thick=0.05):
        """A straight wall from (x1, y1) to (x2, y2). At least 8 cm thick here: a 2 cm board
        is crossed in one step of the kinematic dog (up to 5 cm a step at 0.1 s), so 512 walked
        out through the west board wall with no collision (4x6b_boards round 143)."""
        thick = max(thick, 0.08)
        dx, dy = x2 - x1, y2 - y1
        n = math.hypot(dx, dy)
        if n < 1e-6:
            return
        ux, uy = dx / n, dy / n
        rx, ry = self.gx - x1, self.gy - y1
        s = rx * ux + ry * uy
        d = np.abs(-rx * uy + ry * ux)
        m = (s >= -thick / 2) & (s <= n + thick / 2) & (d <= thick / 2)
        self.h = np.where(m, np.maximum(self.h, height), self.h).astype(np.float32)
        if height >= 0.4:
            self.wall = m if self.wall is None else (self.wall | m)

    def add_terrain_cell(self, fx, fy, yaw, fill='slats', width=1.9, depth=1.1, pipe_top=None):
        """Booklet uneven-terrain cell (sizes are guesses, MEASURE): OSB floor 6 cm up, 40 cm
        side boards, and on top transverse slats (4.5 cm), a pipe lying across (11 cm across)
        or diagonal slats over a mat."""
        base, slat_h, slat_w, side = 0.06, 0.045, 0.09, 0.02
        bars = []

        def f(u, v):
            out = np.full(u.shape, np.nan)
            inside = (u >= 0) & (u <= depth) & (np.abs(v) <= width / 2)
            out[inside] = base
            if fill == 'slats':
                for k in range(int((depth - 0.2) / 0.30)):
                    u0 = 0.2 + 0.30 * k
                    out[inside & (u >= u0) & (u < u0 + slat_w)] = base + slat_h
            elif fill == 'pipe':
                r = 0.055
                du = np.abs(u - depth / 2)
                m = inside & (du < r)
                # pipe_top (above the model origin): the real pipe, a board up to a pipe whose
                # top is 34 cm above the hall floor (caven 23 Nov); otherwise the booklet pipe
                zc = base + r if pipe_top is None else pipe_top - r
                out[m] = zc + np.sqrt(np.maximum(r * r - du[m] ** 2, 0.0))
                if pipe_top is not None:
                    bars.append(m)
            elif fill == 'diag':
                out[inside] = base + 0.01                                  # the mat
                w = (u - v) / math.sqrt(2)
                for k in range(-6, 7):
                    m = inside & (u > 0.15) & (u < depth - 0.15) & (np.abs(w - 0.35 * k) < 0.045)
                    out[m] = base + 0.01 + slat_h
            out[inside & (np.abs(v) > width / 2 - side)] = 0.40
            return out
        self.add_field(fx, fy, yaw, f)
        for m in bars:
            self.bar = m if self.bar is None else (self.bar | m)
        self.obstacles.append((CELL_FILLS[fill], fx, fy, yaw))

    def add_terrain_blocks(self, fx, fy, yaw, width=1.1, depth=1.1, seed=0, empty=0.3,
                           heights=(0.09, 0.19)):
        """The lab's block cell: ~13 cm square blocks 9-19 cm high (14 on average), neighbours
        2.5-10 cm apart, some slots empty (floor shows), the front row whole; 45 cm side walls."""
        h, pitch_u, pitch_v = block_heights(seed, width, depth, empty, heights)

        def f(u, v):
            out = np.full(u.shape, np.nan)
            inside = (u >= 0) & (u <= depth) & (np.abs(v) <= width / 2)
            i = np.clip((u / pitch_u).astype(int), 0, h.shape[0] - 1)
            j = np.clip(((v + width / 2 - CELL_SIDE) / pitch_v).astype(int), 0, h.shape[1] - 1)
            out[inside] = h[i, j][inside]
            out[inside & (np.abs(v) > width / 2 - CELL_SIDE)] = 0.45
            return out
        self.add_field(fx, fy, yaw, f)
        self.obstacles.append(('terrain_blocks', fx, fy, yaw))

    def add_grid_cell(self, fx, fy, yaw, kind, width=1.1, depth=1.1, seed=0):
        """One of the made-up cells of terrain_cells.NEW_CELLS."""
        from .terrain_cells import height_func
        self.add_field(fx, fy, yaw, height_func(kind, width, depth, seed))
        self.obstacles.append((kind, fx, fy, yaw))

    def add_terrain_troughs(self, fx, fy, yaw, width=1.1, depth=1.1):
        """The lab's trough cell: a frame 10 cm high with 4 troughs across the way, 17 cm wide
        and 10 cm deep (down to the floor), 6 cm slats between them; 45 cm side walls."""
        def f(u, v):
            out = np.full(u.shape, np.nan)
            inside = (u >= 0) & (u <= depth) & (np.abs(v) <= width / 2)
            out[inside] = TROUGH_TOP
            for u0 in trough_starts(depth):
                m = inside & (u >= u0) & (u < u0 + TROUGH_W) & \
                    (np.abs(v) < width / 2 - CELL_SIDE - 0.03)
                out[m] = 0.0
            out[inside & (np.abs(v) > width / 2 - CELL_SIDE)] = 0.45
            return out
        self.add_field(fx, fy, yaw, f)
        self.obstacles.append(('terrain_troughs', fx, fy, yaw))

    def add_platform(self, cx, cy, size=1.0, height=0.10):
        """A flat wooden platform filling a course cell (centre cx, cy): the floor of every cell
        that holds no obstacle (caven, 2026-11-10), so there is little height change between
        cells."""
        m = (np.abs(self.gx - cx) <= size / 2) & (np.abs(self.gy - cy) <= size / 2)
        self.h = np.where(m, np.maximum(self.h, height), self.h).astype(np.float32)

    def add_curtain(self, fx, fy, yaw, gap=1.0, post=0.07):
        """Two posts at the sides of a doorway (centre fx, fy; yaw = a crossing direction). The
        cloth hangs from 0.45 m up: it is not ground, so it is not in the heightfield, and the
        kinematic dog walks through it (the real one pushes it aside)."""
        def f(u, v):
            out = np.full(u.shape, np.nan)
            for sgn in (1.0, -1.0):
                m = (np.abs(u) <= post / 2) & (np.abs(v - sgn * (gap / 2 - post / 2)) <= post / 2)
                out[m] = 1.4
            return out
        self.add_field(fx, fy, yaw, f)
        self.obstacles.append(('curtain', fx, fy, yaw))


class DepthCamera:
    """Pinhole depth camera that raycasts the heightfield. Returns points in the optical frame
    (z forward, x right, y down) like a real driver."""

    def __init__(self, hfov_deg=90.0, vfov_deg=65.0, cols=128, rows=80, max_range=5.0,
                 step=0.01, noise=0.004, seed=1):
        self.max_range, self.step, self.noise = max_range, step, noise
        th = math.tan(math.radians(hfov_deg) / 2)
        tv = math.tan(math.radians(vfov_deg) / 2)
        xs = np.linspace(-th, th, cols)
        ys = np.linspace(-tv, tv, rows)
        X, Y = np.meshgrid(xs, ys)
        d = np.stack([X.ravel(), Y.ravel(), np.ones(X.size)], axis=1)
        self.dirs_opt = d / np.linalg.norm(d, axis=1, keepdims=True)
        self.rng = np.random.default_rng(seed)

    def capture(self, world, cam_pos, R_world_opt):
        """cam_pos (3,), R_world_opt (3,3) optical->world. Returns (N,3) optical-frame points."""
        dirs = self.dirs_opt @ R_world_opt.T
        n = dirs.shape[0]
        hit = np.full(n, np.nan)
        alive = np.ones(n, dtype=bool)
        t = self.step
        while t < self.max_range and alive.any():
            idx = np.nonzero(alive)[0]
            p = cam_pos + dirs[idx] * t
            below = p[:, 2] <= world.height(p[:, 0], p[:, 1])
            hit[idx[below]] = t
            alive[idx[below]] = False
            # rays that left the world or went far above anything stop too
            gone = p[:, 2] > 2.0
            alive[idx[gone]] = False
            t += self.step
        ok = ~np.isnan(hit)
        r = hit[ok] + self.rng.normal(0, self.noise, ok.sum())
        return self.dirs_opt[ok] * r[:, None]
