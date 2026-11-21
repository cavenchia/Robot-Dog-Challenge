import numpy as np

from lite3_obstacle_crossing.rooms import RoomParams, find_rooms, occupancy


def wall(x0, y0, x1, y1, h=0.5, n=600):
    t = np.linspace(0, 1, n)
    xs, ys = x0 + t * (x1 - x0), y0 + t * (y1 - y0)
    zs = np.linspace(0.05, h, 12)
    return np.array([(x, y, z) for x, y in zip(xs, ys) for z in zs])


def clutter(cx, cy, size, rng, n=6000):
    x = rng.uniform(cx - size / 2, cx + size / 2, n)
    y = rng.uniform(cy - size / 2, cy + size / 2, n)
    z = rng.uniform(0.1, 1.2, n)
    return np.c_[x, y, z]


def test_walls_alone_are_not_rooms():
    pts = np.vstack([wall(0, 0, 4, 0), wall(0, 1, 4, 1), wall(4, 0, 4, 1)])
    counts, x0, y0 = occupancy(pts, 0.0)
    assert find_rooms(counts, x0, y0, [[1, 0.5], [3, 0.5]]) == []


def test_cluttered_pocket_beside_the_corridor_is_a_room():
    rng = np.random.default_rng(1)
    pts = np.vstack([wall(0, 0, 4, 0), wall(0, 1, 4, 1), clutter(2.0, 1.8, 0.9, rng)])
    counts, x0, y0 = occupancy(pts, 0.0)
    rooms = find_rooms(counts, x0, y0, [[1, 0.5], [3, 0.5]])
    assert len(rooms) == 1
    assert abs(rooms[0].x - 2.0) < 0.2 and abs(rooms[0].y - 1.8) < 0.2


def test_far_furniture_and_ceiling_are_ignored():
    rng = np.random.default_rng(2)
    far = clutter(8.0, 8.0, 1.0, rng)               # lab furniture seen over the walls
    ceiling = np.c_[rng.uniform(0, 4, 4000), rng.uniform(0, 1, 4000), np.full(4000, 2.8)]
    counts, x0, y0 = occupancy(np.vstack([far, ceiling, wall(0, 0, 4, 0)]), 0.0)
    assert find_rooms(counts, x0, y0, [[1, 0.5]]) == []


def test_long_strip_is_not_a_room():
    rng = np.random.default_rng(3)
    strip = np.c_[rng.uniform(0, 6, 30000), rng.uniform(1.0, 2.0, 30000),
                  rng.uniform(0.1, 1.2, 30000)]
    counts, x0, y0 = occupancy(strip, 0.0)
    assert find_rooms(counts, x0, y0, [[3, 0.5]], RoomParams()) == []
