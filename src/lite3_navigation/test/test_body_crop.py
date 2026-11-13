import numpy as np

from lite3_navigation.body_crop import DEFAULT_BOX, outside_box, quat_matrix, xyz_view


def test_points_on_the_body_are_dropped_walls_kept():
    pts = np.array([[0.2, 0.0, 0.1],     # head / cage
                    [-0.3, 0.2, -0.2],   # hind leg
                    [0.8, 0.0, 0.1],     # wall 0.8 m ahead
                    [0.0, 0.5, 0.0],     # wall beside
                    [np.nan, 0, 0]], dtype=np.float32)
    assert outside_box(pts, DEFAULT_BOX).tolist() == [False, False, True, True, True]


def test_sensor_frame_is_moved_into_base_link():
    # Mid-360 mount: 0.187 ahead, 0.125 up, pitched 15 deg down
    a = np.radians(15) / 2
    rot, trans = quat_matrix(0, np.sin(a), 0, np.cos(a)), np.array([0.187, 0, 0.125])
    # a point 0.1 m in front of the sensor is on the dog's nose; 2 m in front is far away
    pts = np.array([[0.1, 0, 0], [2.0, 0, 0]], dtype=np.float32)
    assert outside_box(pts, DEFAULT_BOX, rot, trans).tolist() == [False, True]


def test_xyz_view_reads_packed_cloud():
    pts = np.array([[1, 2, 3, 9], [4, 5, 6, 9]], dtype=np.float32)   # x y z intensity
    rows, xyz = xyz_view(pts.tobytes(), 16, [0, 4, 8])
    assert rows.shape == (2, 16)
    assert xyz.tolist() == [[1, 2, 3], [4, 5, 6]]
