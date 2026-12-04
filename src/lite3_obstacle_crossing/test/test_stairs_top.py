"""The stairs by their top tread, and handrails told from curtains (Iyaad 26 Nov, bag full1)."""
import math

import numpy as np

from lite3_obstacle_crossing.geometry import Candidate, Rect
from lite3_obstacle_crossing.obstacle_types import Tracker
from lite3_obstacle_crossing.stairs_top import OpenFrames, StairsTopMap, open_fraction


def plane(x0, x1, y0, y1, z, step=0.02):
    xs, ys = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    return np.stack([xs.ravel(), ys.ravel(), np.full(xs.size, z)], axis=1)


def sheet(x0, y0, x1, y1, zlo, zhi, step=0.02):
    n = int(np.hypot(x1 - x0, y1 - y0) / step) + 1
    f = np.linspace(0.0, 1.0, n)
    zs = np.arange(zlo, zhi, step)
    xx = np.repeat(x0 + f * (x1 - x0), len(zs))
    yy = np.repeat(y0 + f * (y1 - y0), len(zs))
    return np.stack([xx, yy, np.tile(zs, n)], axis=1)


def stairs(x0=3.77, y0=-0.45, y1=0.45, rails=True):
    """The 26 Nov stairs (measured in full1): treads at 0.12, 0.23 and the top at 0.35, going up
    along +x from x0, symmetric down the far side; handrails 0.62-0.95 m along both sides."""
    parts = []
    edges = [(x0, x0 + 0.18, 0.12), (x0 + 0.18, x0 + 0.40, 0.23), (x0 + 0.40, x0 + 0.94, 0.35),
             (x0 + 0.94, x0 + 1.16, 0.23), (x0 + 1.16, x0 + 1.34, 0.12)]
    for a, b, z in edges:
        parts.append(plane(a, b, y0, y1, z))
        parts.append(sheet(a, y0, a, y1, 0.0, z))       # the riser
    if rails:
        # a sloping handrail tube on each side: a thin line, nothing in between
        for y in (y0 - 0.02, y1 + 0.02):
            xs = np.arange(x0 - 0.1, x0 + 1.45, 0.02)
            mid = x0 + 0.67
            zs = 0.95 - 0.3 * np.abs(xs - mid) / 0.77
            parts.append(np.stack([xs, np.full(xs.size, y), zs], axis=1))
    return np.vstack(parts)


def wall(x0, y0, x1, y1):
    return sheet(x0, y0, x1, y1, 0.0, 0.55)


def floor(x0, x1, y0, y1):
    return plane(x0, x1, y0, y1, 0.0, step=0.04)


def fill(m, pts, robot=(2.6, 0.0), times=3):
    for _ in range(times):
        m.add(pts, 0.0, np.array(robot))


def test_stairs_top_found_firm_along_x():
    m = StairsTopMap(-5.0, -10.0)
    fill(m, np.vstack([stairs(), floor(1.5, 3.7, -0.5, 0.5), wall(1.5, -0.5, 6.0, -0.5)]))
    tops = m.tops()
    assert len(tops) == 1
    t = tops[0]
    assert t.firm and t.rail_sides == 2 and t.low_cells >= 15
    assert abs(t.centre[0] - (3.77 + 0.67)) < 0.08 and abs(t.centre[1]) < 0.08
    assert abs(abs(math.cos(t.axis_yaw)) - 1.0) < 0.05        # the stairs run along x
    assert 0.8 < t.length < 1.0 and 0.45 < t.width < 0.65


def test_top_alone_without_lower_treads_or_rails_is_not_firm():
    # a prop shelf in a room: a flat 0.38 m top, 0.6 x 0.3 m, nothing beside it
    m = StairsTopMap(-5.0, -10.0)
    fill(m, plane(2.3, 2.9, -0.3, 0.0, 0.38))
    tops = m.tops()
    assert all(not t.firm for t in tops)


def test_walls_curtains_and_low_tiles_make_no_top():
    m = StairsTopMap(-5.0, -10.0)
    pts = np.vstack([wall(1.0, 1.0, 4.0, 1.0), wall(1.0, -1.0, 4.0, -1.0),
                     sheet(3.0, -0.5, 3.0, 0.5, 0.15, 0.95),            # the cloth
                     plane(1.5, 2.5, -0.5, 0.5, 0.20),                  # a 20 cm box tile
                     plane(2.6, 3.6, -0.9, -0.2, 0.15)])                # a terrain cell
    fill(m, pts, robot=(0.5, 0.0))
    assert m.tops() == []


def test_a_dog_on_a_box_gives_no_false_top_from_the_wrong_floor():
    # the detector only feeds the map from the hall floor; here a caller that passes a floor
    # 10 cm too high sees the 0.46 m box tops as 0.36: the reason for that gate
    m = StairsTopMap(-5.0, -10.0)
    m.add(plane(2.0, 3.0, -0.5, 0.5, 0.46), 0.10, np.array([1.0, 0.0]))
    m.add(plane(2.0, 3.0, -0.5, 0.5, 0.46), 0.10, np.array([1.0, 0.0]))
    m.add(plane(2.0, 3.0, -0.5, 0.5, 0.46), 0.10, np.array([1.0, 0.0]))
    assert all(not t.firm for t in m.tops())


def test_open_fraction_cloth_vs_handrail():
    sensor = np.array([2.0, 0.0, 0.41])
    behind = sheet(4.0, -0.6, 4.0, 0.6, 0.0, 1.2, step=0.01)      # a wall 1 m behind
    cloth = sheet(3.0, -0.45, 3.0, 0.45, 0.10, 0.95, step=0.01)
    # rays from the sensor: whatever they hit first
    def scan(objs):
        out = []
        for az in np.radians(np.arange(-30, 30, 0.5)):
            for el in np.radians(np.arange(0, 40, 0.5)):
                d = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
                best = None
                for o in objs:
                    rel = o - sensor
                    dist = rel @ d
                    perp = np.linalg.norm(rel - np.outer(dist, d), axis=1)
                    k = (dist > 0) & (perp < 0.008)
                    if np.any(k):
                        r = float(dist[k].min())
                        if best is None or r < best:
                            best = r
                if best is not None:
                    out.append(sensor + best * d)
        return np.array(out)
    tube = np.stack([np.full(60, 3.0), np.linspace(-0.45, 0.45, 60), np.full(60, 0.80)], axis=1)
    h, p = open_fraction(scan([cloth, behind]), sensor, (3.0, 0.0), (0.0, 1.0), 0.9, 0.0)
    assert h + p >= 30 and p / (h + p) < 0.2
    h, p = open_fraction(scan([tube, behind]), sensor, (3.0, 0.0), (0.0, 1.0), 0.9, 0.0)
    assert h + p >= 30 and p / (h + p) > 0.6


def test_open_frames_need_several_clouds():
    of = OpenFrames()
    for _ in range(4):
        of.add((4.5, 0.5), 5, 95)
    assert not of.is_open((4.5, 0.5))
    of.add((4.5, 0.5), 5, 95)
    assert of.is_open((4.52, 0.48)) and not of.is_open((3.2, -1.5))
    for _ in range(10):
        of.add((3.2, -1.5), 95, 5)
    assert not of.is_open((3.2, -1.5))


def cand(x, y, yaw, step=0.22, w=0.8, h=0.85):
    d = np.array([math.cos(yaw), math.sin(yaw)])
    return Candidate(entry_xy=np.array([x, y]), direction=d, entry_width=w,
                     entry_step_height=step, face_width=w, depth=0.35, max_height=h,
                     footprint=Rect(center=np.array([x, y]), axes=np.array([d, [-d[1], d[0]]]),
                                    half=np.array([0.2, w / 2])),
                     num_points=200, inner_height=0.35)


def firm_top(x=4.36, y=0.04):
    m = StairsTopMap(-5.0, -10.0)
    fill(m, stairs(x0=x - 0.67, y0=y - 0.45, y1=y + 0.45))
    tops = [t for t in m.tops() if t.firm]
    assert len(tops) == 1
    return tops


def test_track_facing_the_top_is_typed_stairs():
    tr = Tracker()
    for k in range(12):
        tr.update([cand(4.07, 0.0, 0.0)], ['unknown'], float(k))
    assert tr.tracks[0].type == 'unknown'
    tr.stairs_tops = firm_top()
    tr.update([cand(4.07, 0.0, 0.0)], ['terrain_triangles'], 12.0)
    assert tr.tracks[0].type == 'stairs' and tr.confirmed(tr.tracks[0])
    assert any('typed stairs by the top tread' in e for e in tr.top_events)


def test_track_beside_the_top_or_sideways_is_not_typed():
    tr = Tracker()
    tr.stairs_tops = firm_top()
    for k in range(12):
        tr.update([cand(4.30, -1.40, -math.pi / 2, step=0.15, w=0.8, h=0.29),     # next cell
                   cand(2.10, -0.50, 0.0, step=0.12, w=0.9, h=0.36)], ['unknown', 'unknown'],
                  float(k))
    assert [t.type for t in tr.tracks] == ['unknown', 'unknown']


def test_rail_curtains_dropped_real_curtain_kept():
    tr = Tracker()
    tr.stairs_tops = firm_top()

    def sheet_cand(x, y, yaw):
        c = cand(x, y, yaw, step=0.0, w=0.7, h=0.9)
        c.clearance = 0.3
        return c
    for k in range(5):
        # the rails at y +-0.47 (sheets along x: crossing direction along y) and the real
        # curtain across a passage at (3.3, -1.5)
        tr.update([sheet_cand(4.5, 0.48, math.pi / 2), sheet_cand(4.5, -0.46, -math.pi / 2),
                   sheet_cand(3.3, -1.50, -math.pi / 2)], ['curtain'] * 3, float(k))
    left = [(round(t.x, 1), round(t.y, 1)) for t in tr.tracks if t.type == 'curtain']
    assert left == [(3.3, -1.5)]


def test_no_tops_no_change():
    a, b = Tracker(), Tracker()
    b.stairs_tops, b.open_frames = [], []
    for k in range(15):
        cs = [cand(4.07, 0.0, 0.0), cand(2.0, 1.0, math.pi / 2, step=0.12)]
        a.update(cs, ['unknown', 'terrain_cell'], float(k))
        b.update(cs, ['unknown', 'terrain_cell'], float(k))
    assert [(t.type, t.x, t.y) for t in a.tracks] == [(t.type, t.x, t.y) for t in b.tracks]



def test_second_track_on_the_same_stairs_face_dropped():
    # full2 replay: stairs track 9 (91 looks) and a younger '14:unknown' 0.23 m from it on the
    # same face; the real run crossed such an unknown stairs track in rugged General
    from lite3_obstacle_crossing.obstacle_types import Track
    tr = Tracker()
    tr.tracks = [Track(9, 'unknown', 3.87, 0.15, 0.0, 0.8, 0.22, 0.78, 0.37, 0.84,
                       observations=91, last_seen=0.0),
                 Track(14, 'unknown', 3.91, -0.07, 0.0, 0.9, 0.24, 0.93, 0.37, 0.85,
                       observations=12, last_seen=0.0),
                 Track(20, 'terrain_cell', 2.05, -0.05, 0.0, 0.9, 0.10, 1.0, 1.0, 0.3,
                       observations=50, last_seen=0.0)]
    tr.stairs_tops = firm_top(4.29, -0.04)
    tr.update([], [], 1.0)
    assert [(t.id, t.type) for t in tr.tracks] == [(9, 'stairs'), (20, 'terrain_cell')]
