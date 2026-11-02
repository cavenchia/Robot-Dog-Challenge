"""Heightfield world with the two challenge obstacles, plus a depth-camera raycaster.

Dimensions follow notes/obstacles.md (caven's measurements, 2026-10-29). Each obstacle is
built in its own frame: x = crossing direction starting at the face, y = left along the face.
"""

import math

import numpy as np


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
        """func(u, v) -> height (nan where nothing) in the obstacle frame."""
        u, v = self._local(fx, fy, yaw)
        val = func(u, v)
        self.h = np.where(np.isnan(val), self.h, np.maximum(self.h, val)).astype(np.float32)

    def add_stairs(self, fx, fy, yaw, width=0.80):
        """Aluminium platform: 15 cm step (18 deep), 25 cm top (14 deep), 15 cm step down (18 deep),
        with thin handrail uprights at the corners of the top."""
        def f(u, v):
            out = np.full(u.shape, np.nan)
            inside = np.abs(v) <= width / 2
            out[inside & (u >= 0) & (u < 0.18)] = 0.15
            out[inside & (u >= 0.18) & (u < 0.32)] = 0.25
            out[inside & (u >= 0.32) & (u < 0.50)] = 0.15
            for pu in (0.18, 0.30):
                for pv in (width / 2 + 0.03, -width / 2 - 0.03):
                    post = (np.abs(u - pu - 0.015) < 0.015) & (np.abs(v - pv) < 0.015)
                    out[post] = 1.0
            return out
        self.add_field(fx, fy, yaw, f)
        self.obstacles.append(('stairs', fx, fy, yaw))

    def add_terrain_box(self, fx, fy, yaw, width=1.6, depth=1.6, ramp_deg=15.0):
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
            out[walls] = 0.60
            return out
        self.add_field(fx, fy, yaw, f)
        self.obstacles.append(('terrain_box', fx, fy, yaw))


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
