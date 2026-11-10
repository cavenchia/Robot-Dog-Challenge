"""Ten made-up terrain cells for testing, beyond the lab's three (troughs, triangles, blocks).

Each is one 1.1 m cell like the lab ones: a 6 cm OSB base, 45 cm side walls and a pattern on top,
never more than 11 cm above the floor anywhere, so RUG General (12 cm) or H-Step (15 cm) walks
it and the flat gaits (4 cm) don't. They are guesses at what "uneven terrain" can mean on the day,
not measured cells.

The shape is a height grid of PITCH squares (rows along the crossing direction). The heightfield
the kinematic dog walks on and the Gazebo model are both built from the same grid, so they agree.

  terrain_gravel     tiles of 2-5 cm loose bumps
  terrain_stones     stepping stones 20 cm square, 5 cm up from the base, base between them
  terrain_ramp       5 deg up to a 4 cm landing and back down
  terrain_hurdles    two 5 cm beams across the way
  terrain_logs       three round logs (r 5 cm) lying across
  terrain_washboard  4 cm ribs every 20 cm
  terrain_tilted     a board tilted sideways, 3 cm on one side to 11 cm on the other
  terrain_checker    a 5 cm checkerboard of 20 cm squares
  terrain_platform   a 4 cm platform in the middle of the cell
  terrain_rubble     15 cm tiles of 0-5 cm, neighbours up to 4 cm apart
"""

import math

import numpy as np

PITCH = 0.05            # grid square (m)
BASE = 0.06             # OSB base above the floor
SIDE = 0.02             # side wall thickness
SIDE_H = 0.45           # side wall height
NEW_CELLS = ('terrain_gravel', 'terrain_stones', 'terrain_ramp', 'terrain_hurdles',
             'terrain_logs', 'terrain_washboard', 'terrain_tilted', 'terrain_checker',
             'terrain_platform', 'terrain_rubble')


def cell_grid(kind, width=1.1, depth=1.1, seed=0):
    """Heights (rows along the crossing direction, columns across, left to right as v grows),
    without the side walls. Square i, j covers u in [i, i+1) * PITCH, v from -width/2 + SIDE."""
    rows = int(round(depth / PITCH))
    cols = int(round((width - 2 * SIDE) / PITCH))
    u = (np.arange(rows) + 0.5)[:, None] * PITCH * np.ones((1, cols))
    v = (np.arange(cols) + 0.5)[None, :] * PITCH * np.ones((rows, 1)) - (width / 2 - SIDE)
    rng = np.random.default_rng(seed)
    h = np.full((rows, cols), BASE)
    if kind == 'terrain_gravel':
        t = 2                                            # 10 cm tiles
        bumps = rng.uniform(0.02, 0.05, (rows // t + 1, cols // t + 1))
        h += bumps[(np.arange(rows) // t)[:, None], (np.arange(cols) // t)[None, :]]
    elif kind == 'terrain_stones':
        pu = (u % 0.30) < 0.20
        pv = ((v + 1.0) % 0.30) < 0.20
        h += np.where(pu & pv & (u > 0.05), 0.05, 0.0)
    elif kind == 'terrain_ramp':
        rise = np.minimum(np.minimum(u, depth - u) * math.tan(math.radians(5.0)), 0.04)
        h += np.round(rise / 0.005) * 0.005
    elif kind == 'terrain_hurdles':
        for u0 in (0.35, 0.75):
            h += np.where(np.abs(u - u0) < 0.03, 0.05, 0.0)
    elif kind == 'terrain_logs':
        r = 0.05
        for u0 in (0.25, 0.55, 0.85):
            du = np.abs(u - u0)
            h = np.maximum(h, np.where(du < r, BASE + np.sqrt(np.maximum(r * r - du ** 2, 0)),
                                       0.0))
    elif kind == 'terrain_washboard':
        h += np.where((u % 0.20) >= 0.10, 0.04, 0.0)
    elif kind == 'terrain_tilted':
        h = 0.03 + (v + width / 2 - SIDE) / (width - 2 * SIDE) * 0.08
        h = np.round(h / 0.005) * 0.005
    elif kind == 'terrain_checker':
        h += np.where(((u // 0.20) + ((v + 1.0) // 0.20)) % 2 == 1, 0.05, 0.0)
    elif kind == 'terrain_platform':
        h += np.where((u > 0.30) & (u < 0.80), 0.04, 0.0)
    elif kind == 'terrain_rubble':
        t = 3                                            # 15 cm tiles
        nr, nc = rows // t + 1, cols // t + 1
        tiles = np.zeros((nr, nc))
        for i in range(nr):
            for j in range(nc):
                ref = tiles[i, j - 1] if j else (tiles[i - 1, j] if i else 0.02)
                tiles[i, j] = float(np.clip(ref + rng.uniform(-0.04, 0.04), 0.0, 0.05))
        h += tiles[(np.arange(rows) // t)[:, None], (np.arange(cols) // t)[None, :]]
    else:
        raise ValueError(kind)
    return np.minimum(h, 0.11)


def height_func(kind, width=1.1, depth=1.1, seed=0):
    """f(u, v) -> height (nan outside the cell), for World.add_field."""
    g = cell_grid(kind, width, depth, seed)

    def f(u, v):
        out = np.full(u.shape, np.nan)
        inside = (u >= 0) & (u <= depth) & (np.abs(v) <= width / 2)
        i = np.clip((u / PITCH).astype(int), 0, g.shape[0] - 1)
        j = np.clip(((v + width / 2 - SIDE) / PITCH).astype(int), 0, g.shape[1] - 1)
        out[inside] = g[i, j][inside]
        out[inside & (np.abs(v) > width / 2 - SIDE)] = SIDE_H
        return out
    return f


def boxes(kind, width=1.1, depth=1.1, seed=0):
    """The cell as boxes for Gazebo: [(name, (size_u, size_v, size_z), (cu, cv, cz))] in the
    cell frame (u from the entry face, v to the left, z up), runs of equal height merged."""
    g = cell_grid(kind, width, depth, seed)
    out = [('floor', (depth, width - 2 * SIDE, BASE), (depth / 2, 0.0, BASE / 2))]
    v0 = -(width / 2 - SIDE)
    for i in range(g.shape[0]):
        j = 0
        while j < g.shape[1]:
            k = j
            while k + 1 < g.shape[1] and abs(g[i, k + 1] - g[i, j]) < 1e-4:
                k += 1
            top = float(g[i, j])
            if top > BASE + 1e-4:
                n = k - j + 1
                out.append((f'p{i}_{j}', (PITCH, n * PITCH, top - BASE),
                            ((i + 0.5) * PITCH, v0 + (j + n / 2) * PITCH, BASE + (top - BASE) / 2)))
            elif top < BASE - 1e-4:          # tilted board: lower than the base on one side
                pass
            j = k + 1
    if kind == 'terrain_tilted':
        # the board itself: rebuild without the base, one box per column strip
        out = []
        for j in range(g.shape[1]):
            top = float(g[0, j])
            out.append((f'b{j}', (depth, PITCH, top), (depth / 2, v0 + (j + 0.5) * PITCH, top / 2)))
    for s, name in ((1, 'side_l'), (-1, 'side_r')):
        out.append((name, (depth, SIDE, SIDE_H), (depth / 2, s * (width / 2 - SIDE / 2), SIDE_H / 2)))
    return out
