"""base_flat: base_link without its tilt and height, for slam_toolbox and the LiDAR scan slice.

Why: slam_toolbox computes map -> odom by moving its flat 2D pose of the base frame through the
full 3D odom -> base frame transform (setTransformFromPoses -> tf_->transform). With base_link,
whatever pitch, roll and height FAST-LIO reports for the body at the last scan ends up in
map -> odom. That is the jumping lab map frame seen in the bags (17 deg pitch in cells1, -22 to
-32 cm z on stairs1), and it would happen to our slam_toolbox in exactly the same way.

base_flat sits at base_link's x, y and yaw on odom's z = 0 plane, level with odom. slam_toolbox
with base_frame: base_flat then publishes a map -> odom with no roll, no pitch and no z, so map
and odom share z and "up" (the costmap height shifting in params.py relies on that).

It is published as a child of base_link (base_link -> base_flat) with the same stamp as each
odom -> base_link, so TF can look it up at any time odom -> base_link is known.

No ROS imports, so the tests run anywhere.
"""

import math


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def quat_conj(q):
    return (-q[0], -q[1], -q[2], q[3])


def quat_rotate(q, v):
    x, y, z, _ = quat_mul(quat_mul(q, (v[0], v[1], v[2], 0.0)), quat_conj(q))
    return (x, y, z)


def yaw_of(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def yaw_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def normalise(q):
    n = math.sqrt(sum(c * c for c in q)) or 1.0
    return tuple(c / n for c in q)


def flat_child(t, q, flat_z=0.0):
    """odom -> base_link (translation t, quaternion q as x, y, z, w) to base_link -> base_flat.

    base_flat in odom: (t.x, t.y, flat_z) with base_link's yaw only. Returns (translation,
    quaternion) of base_flat expressed in base_link.
    """
    q = normalise(q)
    qf = yaw_quat(yaw_of(q))
    q_inv = quat_conj(q)
    rot = normalise(quat_mul(q_inv, qf))
    d = (0.0, 0.0, flat_z - t[2])           # base_flat - base_link, in odom
    return quat_rotate(q_inv, d), rot


def compose(t1, q1, t2, q2):
    """(t1, q1) * (t2, q2): the transform of frame 2 in frame 0, given 1 in 0 and 2 in 1."""
    r = quat_rotate(q1, t2)
    return (t1[0] + r[0], t1[1] + r[1], t1[2] + r[2]), normalise(quat_mul(q1, q2))
