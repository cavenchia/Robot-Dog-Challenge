import numpy as np

from lite3_navigation.body_crop import xyz_view
from lite3_navigation.cloud_relay import decimate


def cloud(pts):
    pts = np.asarray(pts, dtype=np.float32)
    return xyz_view(pts.tobytes(), 12, [0, 4, 8])


def test_organized_cloud_keeps_every_nth_row_and_column():
    # 4 x 6 image grid, point (r, c) at x = r, y = c
    pts = [[r, c, 1.0] for r in range(4) for c in range(6)]
    rows, xyz = cloud(pts)
    keep = decimate(rows, xyz, width=6, height=4, stride=2)
    got = np.frombuffer(keep.tobytes(), dtype=np.float32).reshape(-1, 3)[:, :2].tolist()
    assert got == [[0, 0], [0, 2], [0, 4], [2, 0], [2, 2], [2, 4]]


def test_unorganized_cloud_keeps_every_nth_point():
    rows, xyz = cloud([[i, 0, 0] for i in range(10)])
    keep = decimate(rows, xyz, width=10, height=1, stride=3)
    assert np.frombuffer(keep.tobytes(), dtype=np.float32).reshape(-1, 3)[:, 0].tolist() == [0, 3, 6, 9]


def test_max_range_drops_far_points_and_nans():
    rows, xyz = cloud([[1, 0, 0], [5, 0, 0], [np.nan, 0, 0], [0, 2, 1]])
    keep = decimate(rows, xyz, width=4, height=1, stride=1, max_range=3.0)
    assert np.frombuffer(keep.tobytes(), dtype=np.float32).reshape(-1, 3).tolist() == [[1, 0, 0], [0, 2, 1]]


def test_depth_cloud_shrinks_about_stride_squared():
    # Gemini depth cloud: 640 x 480, 3.8 MB; stride 4 is 1/16 of the points
    rows, xyz = cloud(np.ones((480 * 640, 3)))
    keep = decimate(rows, xyz, width=640, height=480, stride=4)
    assert len(keep) == 120 * 160
