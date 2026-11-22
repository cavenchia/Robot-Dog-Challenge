"""The curtain as the one thin sheet standing taller than the maze walls (caven 2026-11-22).

On the real test mazes the curtain can hang between two terrain tiles on ~20 cm boxes: from the
floor the front box hides the cloth's lower edge, and from on a tile the cloth bottom is only
~10 cm above the box top, so the usual "hanging panel with floor under it" test can miss it.
But the curtain (cloth and frame, top bar ~1 m) is taller than the walls (~0.55 m). What else
stands above the walls: room props (compact or thick, in the rooms) and the stairs handrails
(thin rails at 0.70-0.84 m with nothing between them and the treads). The cloth is a sheet:
seen side-on it is a thin line in the top view, and it fills every height band from just above
the walls to near its top bar.

find_tall_sheets() takes points in the map frame and the hall floor height and returns those
sheets. Pure numpy (unit tested in test/test_tall_sheet.py).
"""

from dataclasses import dataclass

import numpy as np


@dataclass
class TallSheetParams:
    band_lo: float = 0.62        # just above the walls (0.55)
    band_hi: float = 1.15        # under people's chests (a person read 1.45 m)
    res: float = 0.05            # top-view grid (m)
    max_range: float = 4.0       # from the dog (m)
    min_cells: int = 8
    min_length: float = 0.55     # the cloth spans a ~0.9-1.0 m cell edge
    max_length: float = 1.4
    max_thickness: float = 0.15
    line_band: float = 0.08      # points this close to the line belong to it (m)
    # the height bands the sheet must fill (10 cm each, from band_lo): a handrail fills one or
    # two of them, the cloth all of them
    sheet_bands: tuple = (0.62, 0.72, 0.82)
    sheet_min_bands: int = 3
    min_cover: float = 0.6       # share of 10 cm slots along the line with points in the band
    rail_pair_gap: tuple = (0.6, 1.2)   # a parallel line this far to the side: a handrail pair


@dataclass
class TallSheet:
    centre: np.ndarray           # (2,) map frame
    along: np.ndarray            # (2,) unit vector along the sheet
    length: float
    top: float                   # highest point above the floor (m)
    num_points: int


def _components(cells):
    """8-connected components of a set of (i, j) grid cells, one cell of gap bridged."""
    left = set(cells)
    out = []
    while left:
        seed = left.pop()
        comp, todo = [seed], [seed]
        while todo:
            i, j = todo.pop()
            for di in (-2, -1, 0, 1, 2):
                for dj in (-2, -1, 0, 1, 2):
                    n = (i + di, j + dj)
                    if n in left:
                        left.remove(n)
                        comp.append(n)
                        todo.append(n)
        out.append(comp)
    return out


def find_tall_sheets(pts, floor_z, robot_xy, p: TallSheetParams = TallSheetParams()):
    """Thin sheets in pts (N x 3, map frame) standing p.band_lo-p.band_hi above floor_z."""
    if pts is None or len(pts) == 0 or not np.isfinite(floor_z):
        return []
    h = pts[:, 2] - floor_z
    d = np.hypot(pts[:, 0] - robot_xy[0], pts[:, 1] - robot_xy[1])
    near = d < p.max_range
    band = near & (h >= p.band_lo) & (h <= p.band_hi)
    if np.count_nonzero(band) < p.min_cells:
        return []
    bp = pts[band]
    ij = np.floor(bp[:, :2] / p.res).astype(np.int64)
    cells = set(map(tuple, ij))
    lines = []
    for comp in _components(cells):
        if len(comp) < p.min_cells:
            continue
        xy = (np.array(comp, dtype=float) + 0.5) * p.res
        c = xy.mean(axis=0)
        w, v = np.linalg.eigh(np.cov((xy - c).T))
        u = v[:, int(np.argmax(w))]
        n = np.array([-u[1], u[0]])
        s = (xy - c) @ u
        t = (xy - c) @ n
        length = float(s.max() - s.min()) + p.res
        thick = float(t.max() - t.min()) + p.res
        if not (p.min_length <= length <= p.max_length) or thick > p.max_thickness:
            continue
        c = c + u * 0.5 * (s.max() + s.min())
        # every point near the line, at any height: the sheet test
        rel = pts[near, :2] - c
        su, tn = rel @ u, rel @ n
        on = (np.abs(tn) < p.line_band) & (np.abs(su) <= length / 2)
        hz = h[near][on]
        su_on = su[on]
        bands = sum(1 for lo in p.sheet_bands if np.any((hz >= lo) & (hz < lo + 0.10)))
        if bands < p.sheet_min_bands:
            continue
        in_band = (hz >= p.band_lo) & (hz <= p.band_hi)
        slots = np.floor((su_on[in_band] + length / 2) / 0.10).astype(int)
        n_slots = max(1, int(round(length / 0.10)))
        cover = len(set(slots.tolist())) / n_slots
        if cover < p.min_cover:
            continue
        lines.append(TallSheet(centre=c, along=u, length=length,
                               top=float(hz.max()) if len(hz) else 0.0,
                               num_points=int(np.count_nonzero(on))))
    # a handrail pair: two parallel lines 0.6-1.2 m apart side by side
    keep = []
    for a in lines:
        pair = False
        for b in lines:
            if b is a or abs(float(a.along @ b.along)) < 0.95:
                continue
            off = b.centre - a.centre
            side = abs(float(off @ np.array([-a.along[1], a.along[0]])))
            ahead = abs(float(off @ a.along))
            if p.rail_pair_gap[0] <= side <= p.rail_pair_gap[1] and ahead < 0.5:
                pair = True
        if not pair:
            keep.append(a)
    return keep
