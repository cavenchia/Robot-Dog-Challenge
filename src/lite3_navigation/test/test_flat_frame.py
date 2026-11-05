"""base_flat: level, on odom z = 0, at base_link's x, y and yaw (no ROS needed)."""

import math

import pytest

from lite3_navigation.flat_frame import compose, flat_child, quat_mul, yaw_of, yaw_quat


def rpy_quat(r, p, y):
    qr = (math.sin(r / 2), 0.0, 0.0, math.cos(r / 2))
    qp = (0.0, math.sin(p / 2), 0.0, math.cos(p / 2))
    return quat_mul(yaw_quat(y), quat_mul(qp, qr))


def roll_pitch(q):
    x, y, z, w = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    return roll, pitch


@pytest.mark.parametrize('pose', [
    ((1.2, -0.4, 0.27), (0.0, math.radians(17), math.radians(40))),   # tilted on the stairs
    ((0.0, 0.0, -0.02), (math.radians(-8.6), math.radians(8.2), 0.0)),  # cells1 start tilt
    ((3.0, 2.0, 0.10), (0.0, 0.0, math.radians(-170))),                # flat, on the course base
])
@pytest.mark.parametrize('flat_z', [0.0, -0.3])
def test_base_flat_is_level_on_the_odom_plane_under_base_link(pose, flat_z):
    t, rpy = pose
    q = rpy_quat(*rpy)
    t_child, q_child = flat_child(t, q, flat_z)
    t_flat, q_flat = compose(t, q, t_child, q_child)       # odom -> base_flat
    assert t_flat[0] == pytest.approx(t[0], abs=1e-9)
    assert t_flat[1] == pytest.approx(t[1], abs=1e-9)
    assert t_flat[2] == pytest.approx(flat_z, abs=1e-9)
    r, p = roll_pitch(q_flat)
    assert r == pytest.approx(0.0, abs=1e-9) and p == pytest.approx(0.0, abs=1e-9)
    assert math.cos(yaw_of(q_flat) - rpy[2]) == pytest.approx(1.0, abs=1e-9)


def test_identity_when_base_link_is_already_flat():
    t_child, q_child = flat_child((2.0, 1.0, 0.0), yaw_quat(1.0))
    assert t_child == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)
    assert abs(q_child[3]) == pytest.approx(1.0)
