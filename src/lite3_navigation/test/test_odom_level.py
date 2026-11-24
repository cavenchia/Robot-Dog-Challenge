"""odom_level floor estimate and drift filter (real dog z sink, 2026-11-22)."""
import numpy as np

from lite3_navigation.odom_level import DriftFilter, floor_height


def plane(x0, x1, y0, y1, z, step=0.05):
    xs, ys = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    return np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, z)])


def test_floor_under_the_dog():
    pts = plane(-3, 3, -3, 3, -0.365)
    assert abs(floor_height(pts, (0.0, 0.0, 0.0)) + 0.365) < 0.01


def test_hall_floor_not_a_box_top_beside_it():
    # the dog on a 20 cm box tile (1 x 1 m), hall floor all round, a box next to it too
    pts = np.vstack([plane(-3, 3, -3, 3, -0.565), plane(-0.5, 0.5, -0.5, 0.5, -0.365),
                     plane(0.5, 1.5, -0.5, 0.5, -0.365)])
    assert abs(floor_height(pts, (0.0, 0.0, 0.0)) + 0.565) < 0.01


def test_sunk_odom_reads_the_floor_lower():
    pts = plane(-3, 3, -3, 3, -0.365 - 0.2)
    assert abs(floor_height(pts, (0.0, 0.0, -0.2)) + 0.565) < 0.01


def test_walls_and_too_few_points():
    walls = np.column_stack([np.full(200, 1.0), np.linspace(-1, 1, 200), np.linspace(-0.3, 0.2, 200)])
    assert floor_height(walls[:5], (0, 0, 0)) is None


def test_drift_filter_smooths_and_jumps_only_when_agreed():
    f = DriftFilter()
    for _ in range(30):
        f.update(-0.02)
    assert abs(f.drift + 0.02) < 0.005
    f.update(-0.20)                 # one stray reading: no jump
    assert abs(f.drift + 0.02) < 0.01
    for _ in range(10):
        f.update(-0.20)
    assert abs(f.drift + 0.20) < 0.01
