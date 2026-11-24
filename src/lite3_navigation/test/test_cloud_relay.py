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


def test_depth_image_projects_like_bag_replay():
    from lite3_navigation.cloud_relay import depth_image_xyz
    K = [500.0, 0, 320.0, 0, 500.0, 240.0, 0, 0, 1]
    img = np.zeros((480, 640), np.uint16)
    img[240, 320] = 1500            # centre pixel, 1.5 m straight ahead
    img[240, 510] = 1000            # u = 510: 1.0 m deep, (510-320)/500 = 0.38 m right
    img[0, 0] = 5000                # beyond max_range
    xyz = depth_image_xyz(img.tobytes(), 640, 480, 640 * 2, '16UC1', K, stride=1, max_range=3.0)
    got = xyz[np.argsort(xyz[:, 0])]
    assert np.allclose(got, [[0.0, 0.0, 1.5], [0.38, 0.0, 1.0]], atol=1e-5)


def test_depth_image_stride_and_float_encoding():
    from lite3_navigation.cloud_relay import depth_image_xyz
    K = [500.0, 0, 320.0, 0, 500.0, 240.0, 0, 0, 1]
    img = np.full((480, 640), 2.0, np.float32)
    img[0, 0] = np.nan
    xyz = depth_image_xyz(img.tobytes(), 640, 480, 640 * 4, '32FC1', K, stride=4)
    assert len(xyz) == 120 * 160 - 1 and xyz.dtype == np.float32


def _livox_cdr(frame, pts, sec=12, nsec=345):
    """A CDR-serialized livox_ros_driver2/CustomMsg built by hand (little endian)."""
    import struct
    b = bytearray(b'\x00\x01\x00\x00')

    def pad(n):
        while (len(b) - 4) % n:
            b.append(0)
    b += struct.pack('<iI', sec, nsec)
    f = frame.encode() + b'\0'
    b += struct.pack('<I', len(f)) + f
    pad(8)
    b += struct.pack('<Q', 99)
    pad(4)
    b += struct.pack('<I', len(pts)) + bytes([1, 0, 0, 0])
    pad(4)
    b += struct.pack('<I', len(pts))
    for k, (x, y, z, r) in enumerate(pts):
        pad(4)
        b += struct.pack('<IfffBBB', k, x, y, z, r, 0, 2)
    return bytes(b)


def test_parse_livox_custom_frames_of_any_length():
    from lite3_navigation.cloud_relay import parse_livox_custom, livox_cloud_bytes
    pts = [(1.0, 2.0, 3.0, 10), (0.0, 0.0, 0.0, 5), (-4.5, 0.25, 1.5, 200)]
    for frame in ('livox_frame', 'a', 'abcd', 'abcdefg'):    # every string padding case
        sec, nsec, fr, got = parse_livox_custom(_livox_cdr(frame, pts))
        assert (sec, nsec, fr) == (12, 345, frame)
        assert len(got) == 3 and list(got['line']) == [2, 2, 2]
        assert np.allclose(got['x'], [1.0, 0.0, -4.5]) and np.allclose(got['z'], [3, 0, 1.5])
        rows = livox_cloud_bytes(got)                           # the zero point is dropped
        assert rows.shape == (2, 4) and np.allclose(rows[1], [-4.5, 0.25, 1.5, 200])


def test_parse_livox_custom_empty_and_truncated():
    import pytest
    from lite3_navigation.cloud_relay import parse_livox_custom
    assert len(parse_livox_custom(_livox_cdr('livox_frame', []))[3]) == 0
    with pytest.raises(ValueError):
        parse_livox_custom(_livox_cdr('livox_frame', [(1, 2, 3, 4)] * 5)[:-10])
