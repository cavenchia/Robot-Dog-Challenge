"""Step edges measured from the LiDAR, remembered on a fixed map grid (caven 2026-11-22).

On the real course most terrain tiles sit on ~20 cm boxes, and a back-off or a side step over a
box edge drops a leg off it (box_one test: "backing off 0.30 m" took the dog backwards off the
box). FAST-LIO z barely shows the box (+0.019 m on top of it) and a tile's label can be wrong,
so the guard is measured: an edge is two flat patches 5-15 cm apart in one scan whose heights
differ by 12 cm or more. Heights are compared only within one scan, so odom z drift between
scans doesn't make or hide an edge; only the edge's xy is remembered.

The Mid-360 can't see low things within ~0.8 m of the dog, so what is behind and beside it comes
from earlier scans, and space never seen counts as a possible edge (the mission refuses there).

Published as an OccupancyGrid in the map frame (EDGE 100, SEEN 0, unknown -1).
No ROS imports here (test/test_step_edges.py).
"""

import math

import numpy as np

EDGE, SEEN, UNKNOWN = 100, 0, -1


class EdgeMap:
    def __init__(self, x0, y0, size=24.0, res=0.05, step=0.12, reach=0.15, flat=0.05,
                 min_pts=2, radius=3.0, support=2, support_rise=0.15):
        self.res, self.step, self.flat, self.min_pts, self.radius = res, step, flat, min_pts, radius
        # cells (support * res m) past the high side that must be raised as well (0 = off), and
        # at most support_rise above it (a block on the box top behind the box's edge)
        self.support, self.support_rise = support, support_rise
        self.x0, self.y0 = x0, y0
        n = int(round(size / res))
        self.n = n
        self.seen = np.zeros((n, n), np.uint8)
        self.edge = np.zeros((n, n), np.uint8)
        r = int(math.ceil(reach / res))
        self.offsets = [(i, j) for i in range(0, r + 1) for j in range(-r, r + 1)
                        if (i > 0 or j > 0) and math.hypot(i, j) * res <= reach + 1e-6]

    def update(self, pts, robot_xy):
        """pts: (N, 3) map-frame points of one scan (the dog's own body already cropped)."""
        if pts is None or len(pts) == 0:
            return
        k = np.hypot(pts[:, 0] - robot_xy[0], pts[:, 1] - robot_xy[1]) < self.radius
        k &= np.isfinite(pts).all(axis=1)
        p = pts[k]
        if len(p) == 0:
            return
        ix = np.floor((p[:, 0] - self.x0) / self.res).astype(int)
        iy = np.floor((p[:, 1] - self.y0) / self.res).astype(int)
        ok = (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
        ix, iy, z = ix[ok], iy[ok], p[ok, 2]
        if len(z) == 0:
            return
        # a window round the scan's points
        ax, ay = ix.min(), iy.min()
        w, h = ix.max() - ax + 1, iy.max() - ay + 1
        lx, ly = ix - ax, iy - ay
        zmin = np.full((w, h), np.inf)
        zmax = np.full((w, h), -np.inf)
        cnt = np.zeros((w, h), np.int32)
        np.minimum.at(zmin, (lx, ly), z)
        np.maximum.at(zmax, (lx, ly), z)
        np.add.at(cnt, (lx, ly), 1)
        seen = self.seen[ax:ax + w, ay:ay + h]
        seen[...] = np.minimum(seen.astype(np.int16) + (cnt > 0), 255)
        # flat patches only: a wall, a box side, the curtain cloth or a leg spans more than
        # `flat` in height within one cell and is never one side of an edge
        surf = np.where((cnt >= self.min_pts) & (zmax - zmin <= self.flat), zmin, np.nan)
        mark = np.zeros((w, h), bool)

        def at(si, sj):
            """surf shifted: out[i, j] = surf[i + si, j + sj] (nan off the window)."""
            out = np.full((w, h), np.nan)
            ia0, ia1 = max(0, -si), w - max(0, si)
            ja0, ja1 = max(0, -sj), h - max(0, sj)
            if ia1 > ia0 and ja1 > ja0:
                out[ia0:ia1, ja0:ja1] = surf[ia0 + si:ia1 + si, ja0 + sj:ja1 + sj]
            return out

        k = self.support
        for di, dj in self.offsets:
            ia0, ia1 = max(0, -di), w - max(0, di)
            ja0, ja1 = max(0, -dj), h - max(0, dj)
            if ia1 <= ia0 or ja1 <= ja0:
                continue
            a = surf
            b = at(di, dj)
            ui, uj = int(np.sign(di)), int(np.sign(dj))
            with np.errstate(invalid='ignore'):
                if k > 0:
                    # the raised side must go on past the edge: a surface `support` cells further
                    # out, raised over the low side too. A thin wall's face, hit by one ring of a
                    # sparse scan, is a "flat patch" at 20-50 cm with nothing beyond it (the far
                    # side is hidden): 3x5_real E tr29 t1, "not side-stepping right: a step edge
                    # 0.25 m off (+0.25 beside)" at the dead end's side wall, ~300 s to the end
                    bb = at(di + k * ui, dj + k * uj)       # beyond b, away from a
                    aa = at(-k * ui, -k * uj)               # beyond a, away from b
                    up = (b - a >= self.step) & (bb - a >= self.step) & \
                        (bb - b <= self.support_rise)
                    down = (a - b >= self.step) & (aa - b >= self.step) & \
                        (aa - a <= self.support_rise)
                    d = (up | down)[ia0:ia1, ja0:ja1]
                else:
                    d = np.abs(a - b)[ia0:ia1, ja0:ja1] >= self.step
            mark[ia0:ia1, ja0:ja1] |= d
            mark[ia0 + di:ia1 + di, ja0 + dj:ja1 + dj] |= d
        edge = self.edge[ax:ax + w, ay:ay + h]
        edge[...] = np.minimum(edge.astype(np.int16) + mark, 255)

    def mark_walked(self, robot, half_len=0.30, half_wid=0.18):
        """The dog's own footprint at robot (x, y, yaw) is floor it stood on: seen, whatever
        the LiDAR (blind within ~0.8 m) saw of it. 3x5_real E tr28 t1: on the stairs, every
        back-off refused for "100% of the floor behind never seen", the floor it had just
        walked over. Edges stay as measured."""
        c, s = math.cos(robot[2]), math.sin(robot[2])
        us = np.arange(-half_len, half_len + 1e-6, self.res / 2)
        vs = np.arange(-half_wid, half_wid + 1e-6, self.res / 2)
        U, V = np.meshgrid(us, vs)
        X = robot[0] + c * U - s * V
        Y = robot[1] + s * U + c * V
        ix = np.floor((X.ravel() - self.x0) / self.res).astype(int)
        iy = np.floor((Y.ravel() - self.y0) / self.res).astype(int)
        ok = (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
        ix, iy = ix[ok], iy[ok]
        self.seen[ix, iy] = np.maximum(self.seen[ix, iy], 1)

    def window(self, robot_xy, half=2.5, min_hits=2):
        """(x0, y0, w, h, int8 data row-major as OccupancyGrid wants: index = y * w + x)."""
        i0 = max(0, int((robot_xy[0] - half - self.x0) / self.res))
        j0 = max(0, int((robot_xy[1] - half - self.y0) / self.res))
        i1 = min(self.n, int((robot_xy[0] + half - self.x0) / self.res) + 1)
        j1 = min(self.n, int((robot_xy[1] + half - self.y0) / self.res) + 1)
        if i1 <= i0 or j1 <= j0:
            return None
        s = self.seen[i0:i1, j0:j1]
        e = self.edge[i0:i1, j0:j1]
        out = np.where(e >= min_hits, EDGE, np.where(s > 0, SEEN, UNKNOWN)).astype(np.int8)
        return (self.x0 + i0 * self.res, self.y0 + j0 * self.res, i1 - i0, j1 - j0,
                out.T.ravel())


def edge_check(grid, robot, half_len, half_wid, direction, reach=0.5, unknown_max=0.3,
               inside=None, walled=None, walked=None, stepping_only=False):
    """Is a move of the dog safe from box edges? grid = (x0, y0, res, w, h, data int8 array
    row-major); robot (x, y, yaw); direction 'back' or +1/-1 (side step left/right).
    Returns None if clear, else a reason string. An edge anywhere under the body (but its
    nose), behind it or beside it within `reach` refuses; so does more than `unknown_max` of
    the floor never seen in the strip the move goes into. inside(X, Y) -> bool array: floor
    outside the course outline (seen through a wall gap) never counts as seen there.
    walled(x, y) -> bool: a mapped wall stands between the dog and that point; an edge there
    is on the far side of the wall (the stairs beside a cell wall) and does not count."""
    x0, y0, res, w, h, data = grid
    data = np.asarray(data, dtype=np.int16).reshape(h, w)
    c, s = math.cos(robot[2]), math.sin(robot[2])
    # cell centres in a box round the dog
    r = half_len + reach + 0.1
    i0 = max(0, int((robot[0] - r - x0) / res))
    i1 = min(w, int((robot[0] + r - x0) / res) + 1)
    j0 = max(0, int((robot[1] - r - y0) / res))
    j1 = min(h, int((robot[1] + r - y0) / res) + 1)
    if i1 <= i0 or j1 <= j0:
        return 'no step-edge map here'
    xs = x0 + (np.arange(i0, i1) + 0.5) * res
    ys = y0 + (np.arange(j0, j1) + 0.5) * res
    X, Y = np.meshgrid(xs, ys)                  # (rows j, cols i)
    D = data[j0:j1, i0:i1]
    u = c * (X - robot[0]) + s * (Y - robot[1])
    v = -s * (X - robot[0]) + c * (Y - robot[1])
    near = (u >= -(half_len + reach)) & (u <= half_len - 0.10) & (np.abs(v) <= half_wid + reach)
    if stepping_only and direction != 'back':
        # a side step on level floor: only edges on the stepping side, alongside the body
        # (caven 2026-11-24, card: an edge behind the tail or on the other side is never
        # stepped over by a sideways move)
        sv_ = v * (1 if direction > 0 else -1)
        near = (sv_ >= 0.0) & (sv_ <= half_wid + reach) & (np.abs(u) <= half_len)
    hit = near & (D == EDGE)
    if hit.any() and walled is not None:
        for jj, ii in zip(*np.nonzero(hit)):
            if walled(X[jj, ii], Y[jj, ii]):
                hit[jj, ii] = False
    if hit.any():
        k = np.argmax(np.where(hit, -np.hypot(u, v), -np.inf))
        return f'a step edge {math.hypot(u.flat[k], v.flat[k]):.2f} m off ' \
               f'({u.flat[k]:+.2f} along, {v.flat[k]:+.2f} beside)'
    if direction == 'back':
        strip = (u >= -(half_len + reach)) & (u <= -half_len) & (np.abs(v) <= half_wid)
        where = 'behind'
    else:
        sv = v * (1 if direction > 0 else -1)
        strip = (sv >= half_wid) & (sv <= half_wid + reach) & (np.abs(u) <= half_len)
        where = 'left' if direction > 0 else 'right'
    total = np.count_nonzero(strip)
    if total == 0:
        return None
    unseen = D == UNKNOWN
    if inside is not None:
        unseen = unseen | ~np.asarray(inside(X, Y), dtype=bool)
    if walked is not None and len(walked):
        # floor the dog itself stood on counts as seen (its width with the legs, 0.22 m)
        P = np.asarray(walked, dtype=float).reshape(-1, 2)
        P = P[np.hypot(P[:, 0] - robot[0], P[:, 1] - robot[1]) < r + 0.3]
        for px, py in P:
            unseen = unseen & (np.hypot(X - px, Y - py) > 0.22)
    if walled is not None:
        # floor beyond a mapped wall is no floor the move goes onto: E tr144 t1, on the hall
        # floor in a dead-end cell beside its wall, "51% of the floor right never seen" x168
        for jj, ii in zip(*np.nonzero(strip & unseen)):
            if walled(X[jj, ii], Y[jj, ii]):
                strip[jj, ii] = False
                unseen[jj, ii] = False
        total = np.count_nonzero(strip)
        if total == 0:
            return None
    unk = np.count_nonzero(strip & unseen) / total
    if unk > unknown_max:
        return f'{100 * unk:.0f}% of the floor {where} never seen'
    return None


def edge_check_back(grid, robot, half_len, half_wid, dist, behind=0.10, side=0.03,
                    unknown_max=0.3, inside=None, walked=None):
    """The one exception to C15 (caven 2026-11-22, "one slow back-off"): frozen on a tile, a
    straight back-off of dist is safe if no measured edge lies under the rear half of the body
    or its path back plus `behind` past the tail (marked cells are the near side of a step, so the step
    itself is further), within half_wid + side of the centre line, and the floor that
    way is mostly seen. An edge beside the body, outside that strip, is parallel to the move
    and never crossed by it. Returns None if clear, else a reason string."""
    x0, y0, res, w, h, data = grid
    data = np.asarray(data, dtype=np.int16).reshape(h, w)
    c, s = math.cos(robot[2]), math.sin(robot[2])
    r = half_len + dist + behind + 0.1
    i0 = max(0, int((robot[0] - r - x0) / res))
    i1 = min(w, int((robot[0] + r - x0) / res) + 1)
    j0 = max(0, int((robot[1] - r - y0) / res))
    j1 = min(h, int((robot[1] + r - y0) / res) + 1)
    if i1 <= i0 or j1 <= j0:
        return 'no step-edge map here'
    X, Y = np.meshgrid(x0 + (np.arange(i0, i1) + 0.5) * res, y0 + (np.arange(j0, j1) + 0.5) * res)
    D = data[j0:j1, i0:i1]
    u = c * (X - robot[0]) + s * (Y - robot[1])
    v = -s * (X - robot[0]) + c * (Y - robot[1])
    # (from the centre back: an edge under the front half is moved away from, e.g. the front
    # feet up on a step with the nose at a wall)
    path = (u >= -(half_len + dist + behind)) & (u <= 0.0) & (np.abs(v) <= half_wid + side)
    hit = path & (D == EDGE)
    if hit.any():
        k = np.argmax(np.where(hit, -np.hypot(u, v), -np.inf))
        return f'a step edge in the way back ({u.flat[k]:+.2f} along, {v.flat[k]:+.2f} beside)'
    strip = (u >= -(half_len + dist + behind)) & (u <= -half_len) & (np.abs(v) <= half_wid)
    total = np.count_nonzero(strip)
    if total == 0:
        return None
    unseen = D == UNKNOWN
    if inside is not None:
        unseen = unseen | ~np.asarray(inside(X, Y), dtype=bool)
    if walked is not None and len(walked):
        # floor the dog itself stood on counts as seen (the Mid-360 never looks at the floor
        # right behind it: B real_715r3, front feet up on the troughs 0.3 m from the start,
        # "57% of the floor behind never seen" x407, frozen the whole run)
        P = np.asarray(walked, dtype=float).reshape(-1, 2)
        near = np.hypot(P[:, 0] - robot[0], P[:, 1] - robot[1]) < r + 0.2
        for px, py in P[near]:
            # (0.22: the body's own width with the legs, 0.20 either side. At 0.15 the trail
            # left the strip's outer 5 cm either side "never seen": E tr143 t1, "32% of the
            # floor behind never seen" x124 on floor it had walked up)
            unseen = unseen & (np.hypot(X - px, Y - py) > 0.22)
    unk = np.count_nonzero(strip & unseen) / total
    if unk > unknown_max:
        return f'{100 * unk:.0f}% of the floor behind never seen'
    return None


def swept_points(robot, half_len, half_wid, phi, dist, pts_x, pts_y):
    """Which of the points (arrays) does the body rectangle cover at some point of a straight
    move of dist m at body-frame angle phi (0 ahead, +pi/2 left) from robot (x, y, yaw), on the
    side the body moves towards (their projection on the move direction >= 0: what is already
    under the trailing part is moved away from)? Bool array."""
    c, s = math.cos(robot[2]), math.sin(robot[2])
    mx, my = math.cos(robot[2] + phi), math.sin(robot[2] + phi)
    dx, dy = pts_x - robot[0], pts_y - robot[1]
    lead = dx * mx + dy * my >= 0.0
    hit = np.zeros(np.shape(pts_x), dtype=bool)
    n = max(1, int(math.ceil(dist / 0.025)))
    for k in range(n + 1):
        t = dist * k / n
        qx, qy = dx - t * mx, dy - t * my
        u = c * qx + s * qy
        v = -s * qx + c * qy
        hit |= (np.abs(u) <= half_len) & (np.abs(v) <= half_wid)
    return hit & lead


def edge_check_move(grid, robot, half_len, half_wid, phi, dist):
    """caven 2026-11-24 card ("Yes, one 0.20 m move to centre"): a straight move of dist m at
    body-frame angle phi is clear of box edges if no measured edge lies in the area the body
    sweeps on its leading side. None if clear, else a reason string."""
    x0, y0, res, w, h, data = grid
    data = np.asarray(data, dtype=np.int16).reshape(h, w)
    r = math.hypot(half_len, half_wid) + dist + 0.1
    i0 = max(0, int((robot[0] - r - x0) / res))
    i1 = min(w, int((robot[0] + r - x0) / res) + 1)
    j0 = max(0, int((robot[1] - r - y0) / res))
    j1 = min(h, int((robot[1] + r - y0) / res) + 1)
    if i1 <= i0 or j1 <= j0:
        return 'no step-edge map here'
    X, Y = np.meshgrid(x0 + (np.arange(i0, i1) + 0.5) * res, y0 + (np.arange(j0, j1) + 0.5) * res)
    D = data[j0:j1, i0:i1]
    hit = swept_points(robot, half_len, half_wid, phi, dist, X, Y) & (D == EDGE)
    if hit.any():
        k = np.argmax(np.where(hit, -np.hypot(X - robot[0], Y - robot[1]), -np.inf))
        return f'a step edge that way ({X.flat[k]:.2f},{Y.flat[k]:.2f})'
    return None
