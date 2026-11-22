"""Low points seen through a gap in a wall are not obstacles on this side of it (3x5_real E tr29
t1: the blocks tile behind the dead end's wall, seen through the board slots, became two
triangles tracks in the flat dead end)."""
import numpy as np

from lite3_obstacle_crossing.geometry import DetectorParams, detect_obstacles


def plane(x0, x1, y0, y1, z, step=0.02):
    xs, ys = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    return np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, z)])


def slotted_wall(x, y0, y1, h=0.55, slots=((0.2, 0.4), (0.6, 0.8)), step=0.02):
    """A wall face at x with see-through slots at 0.215-0.335 m between the given y ranges."""
    ys, zs = np.meshgrid(np.arange(y0, y1, step), np.arange(0.0, h, step))
    ys, zs = ys.ravel(), zs.ravel()
    hole = np.zeros(ys.size, bool)
    for a, b in slots:
        hole |= (ys >= a) & (ys < b) & (zs > 0.215) & (zs < 0.335)
    return np.column_stack([np.full((~hole).sum(), x), ys[~hole], zs[~hole]])


def box():
    xs = np.arange(1.56, 2.2, 0.02)
    ys, zs = np.meshgrid(np.arange(-0.2, 0.9, 0.02), np.arange(0.0, 0.2, 0.02))
    face = np.column_stack([np.full(ys.size, 1.56), ys.ravel(), zs.ravel()])
    return np.vstack([plane(1.56, 2.2, -0.2, 0.9, 0.20), face]), xs


def scene():
    # the dog at x 0 looking +x at a wall at x 1.5; a 20 cm box tile behind it (x 1.55-2.3),
    # seen only through the slots: the strips of it that a ray through a slot reaches
    floor = plane(0.3, 1.5, -0.5, 1.0, 0.0)
    wall = slotted_wall(1.5, -0.5, 1.0)
    b, _ = box()
    return np.vstack([floor, wall, b])


def test_tile_seen_through_wall_slots_is_dropped():
    pts = scene()
    _, cands = detect_obstacles(pts, np.array([0.19, 0.3]), DetectorParams(), sensor_z=0.47)
    low = [c for c in cands if c.entry_step_height > 0.05]
    assert not low
    # (without the sensor height, the old way, the same scene shows the tile)
    _, old = detect_obstacles(pts, np.array([0.19, 0.3]), DetectorParams())
    assert [c for c in old if c.entry_step_height > 0.05]


def test_same_tile_in_the_open_is_kept():
    floor = plane(0.3, 1.56, -0.5, 1.0, 0.0)
    b, _ = box()
    _, cands = detect_obstacles(np.vstack([floor, b]), np.array([0.19, 0.3]),
                                DetectorParams(), sensor_z=0.47)
    assert cands
