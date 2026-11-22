"""The curtain as a thin sheet taller than the walls (caven 2026-11-22)."""
import numpy as np

from lite3_obstacle_crossing.tall_sheet import find_tall_sheets


def sheet(x0, y0, x1, y1, zlo, zhi, step=0.02):
    n = int(np.hypot(x1 - x0, y1 - y0) / step) + 1
    out = []
    for k in range(n):
        f = k / max(n - 1, 1)
        for z in np.arange(zlo, zhi, step):
            out.append((x0 + f * (x1 - x0), y0 + f * (y1 - y0), z))
    return np.array(out)


def wall(x0, y0, x1, y1):
    return sheet(x0, y0, x1, y1, 0.0, 0.55)


def test_cloth_between_two_boxes_is_found():
    # a cloth from 0.30 to 1.0 m on a cell edge, a 20 cm box on both sides, walls beside it
    pts = np.vstack([sheet(2.0, 1.04, 2.0, 1.98, 0.30, 1.0),
                     wall(1.0, 1.02, 3.0, 1.02), wall(1.0, 2.0, 3.0, 2.0),
                     sheet(1.0, 1.1, 1.98, 1.1, 0.0, 0.2), sheet(2.02, 1.1, 3.0, 1.1, 0.0, 0.2)])
    s = find_tall_sheets(pts, 0.0, (0.5, 1.5))
    assert len(s) == 1
    assert abs(s[0].centre[0] - 2.0) < 0.05 and abs(s[0].centre[1] - 1.51) < 0.08
    assert abs(abs(s[0].along[1]) - 1.0) < 0.05
    assert 0.8 < s[0].length < 1.1


def test_cloth_seen_only_above_a_front_box():
    pts = sheet(2.0, 1.04, 2.0, 1.98, 0.62, 1.0)
    assert len(find_tall_sheets(pts, 0.0, (0.5, 1.5))) == 1


def test_walls_alone_are_not_a_sheet():
    pts = np.vstack([wall(0, 0, 3, 0), wall(0, 1, 3, 1)])
    assert find_tall_sheets(pts, 0.0, (1.5, 0.5)) == []


def test_handrails_are_not_a_sheet():
    # two rails at 0.75-0.80 m, 0.9 m apart, along the stairs; treads below
    pts = np.vstack([sheet(2.0, 1.05, 3.0, 1.05, 0.75, 0.80), sheet(2.0, 1.95, 3.0, 1.95, 0.75, 0.80),
                     sheet(2.0, 1.1, 2.0, 1.9, 0.0, 0.15)])
    assert find_tall_sheets(pts, 0.0, (1.0, 1.5)) == []


def test_a_bulky_room_prop_is_not_a_sheet():
    xs, ys, zs = np.meshgrid(np.arange(2.0, 2.5, 0.03), np.arange(1.2, 1.6, 0.03),
                             np.arange(0.0, 0.95, 0.05))
    pts = np.column_stack([xs.ravel(), ys.ravel(), zs.ravel()])
    assert find_tall_sheets(pts, 0.0, (1.0, 1.4)) == []


def test_heights_from_the_hall_floor_not_a_box_top():
    # the dog on a tile: floor_z is the hall floor (0.0); the same cloth is found
    pts = sheet(2.0, 1.04, 2.0, 1.98, 0.30, 1.0) + np.array([0.0, 0.0, 0.0])
    assert len(find_tall_sheets(pts, 0.0, (1.5, 1.5))) == 1
    assert find_tall_sheets(pts, 0.40, (1.5, 1.5)) == []
