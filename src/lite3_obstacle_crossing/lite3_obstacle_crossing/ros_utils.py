"""Small ROS helpers shared by the nodes."""

import math

import numpy as np
from geometry_msgs.msg import Pose, PoseStamped
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.time import Time
from sensor_msgs_py import point_cloud2

from .geometry import quat_to_matrix, quat_to_yaw, yaw_to_quat


def velocity_qos(best_effort=False):
    # On unit 07 /cmd_vel is subscribed by /lite3_domain_bridge_14 with RELIABLE, which ignores a
    # best-effort publisher. A reliable publisher also matches best-effort subscribers.
    return QoSProfile(
        depth=1,
        history=HistoryPolicy.KEEP_LAST,
        reliability=ReliabilityPolicy.BEST_EFFORT if best_effort else ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE)


def simple_cmd_qos():
    # /lite3_domain_bridge_14 subscribes to /simple_cmd with RELIABLE + TRANSIENT_LOCAL (like
    # `ros2 topic pub`), so a volatile publisher is ignored. Depth 1: a late joiner only gets the
    # last command.
    return QoSProfile(
        depth=1,
        history=HistoryPolicy.KEEP_LAST,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL)


def cloud_to_xyz(msg, max_points=60000):
    pts = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
    arr = np.column_stack([pts['x'], pts['y'], pts['z']]).astype(np.float64) \
        if len(pts) else np.zeros((0, 3))
    if len(arr) > max_points:
        arr = arr[np.random.default_rng(0).choice(len(arr), max_points, replace=False)]
    return arr


def transform_points(pts, tf):
    t = tf.transform.translation
    q = tf.transform.rotation
    R = quat_to_matrix(q.x, q.y, q.z, q.w)
    return pts @ R.T + np.array([t.x, t.y, t.z])


def lookup_xyyaw(buffer, target, source, time=None, timeout=0.0):
    """(x, y, yaw) of `source` frame origin in `target`, or None."""
    from rclpy.duration import Duration
    try:
        tf = buffer.lookup_transform(target, source, time or Time(),
                                     timeout=Duration(seconds=timeout))
    except Exception:
        return None
    t = tf.transform.translation
    q = tf.transform.rotation
    return t.x, t.y, quat_to_yaw(q.x, q.y, q.z, q.w)


_LAST_TF = {}


def _lookup_cached(buffer, target, source, max_age=3.0):
    """lookup_transform at the latest time; when it fails, the last good one from the past
    max_age s (wall clock), else raises. The tilt and roll guards read None as "level" and let
    a side step through: B real_707r5 (a TF-heavy run) side-stepped at tilt 24, rolled 21,
    and fell at 34 deg."""
    import time as _time
    key = (id(buffer), target, source)
    try:
        tf = buffer.lookup_transform(target, source, Time())
    except Exception:
        hit = _LAST_TF.get(key)
        if hit is not None and _time.monotonic() - hit[0] <= max_age:
            return hit[1]
        raise
    _LAST_TF[key] = (_time.monotonic(), tf)
    return tf


def lookup_z_tilt(buffer, target, source):
    """(z, tilt in rad) of `source` in `target`: height and how far the body leans from level
    (the bigger of pitch and roll), or None."""
    try:
        tf = _lookup_cached(buffer, target, source)
    except Exception:
        return None
    q = tf.transform.rotation
    # the body z axis in the target frame; its angle from vertical is the lean
    zx = 2 * (q.x * q.z + q.w * q.y)
    zy = 2 * (q.y * q.z - q.w * q.x)
    zz = 1 - 2 * (q.x * q.x + q.y * q.y)
    return tf.transform.translation.z, math.atan2(math.hypot(zx, zy), zz)


def lookup_side_lean(buffer, target, source):
    """How far `source` leans sideways (roll, rad, from the body z axis across its heading),
    or None. A slope taken head-on (a ramp) leans along the heading, not across it."""
    try:
        tf = _lookup_cached(buffer, target, source)
    except Exception:
        return None
    q = tf.transform.rotation
    zx = 2 * (q.x * q.z + q.w * q.y)
    zy = 2 * (q.y * q.z - q.w * q.x)
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    side = -zx * math.sin(yaw) + zy * math.cos(yaw)
    return abs(math.asin(max(-1.0, min(1.0, side))))


def lookup_roll_side(buffer, target, source):
    """Which side `source` rolls to: +1 left (its up axis tips left, the left feet lower),
    -1 right, with the roll (rad); or None."""
    try:
        tf = buffer.lookup_transform(target, source, Time())
    except Exception:
        return None
    q = tf.transform.rotation
    zx = 2 * (q.x * q.z + q.w * q.y)
    zy = 2 * (q.y * q.z - q.w * q.x)
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    side = -zx * math.sin(yaw) + zy * math.cos(yaw)
    return (1 if side > 0 else -1), abs(math.asin(max(-1.0, min(1.0, side))))


def lookup_nose_pitch(buffer, target, source):
    """Signed pitch of `source` (rad): + nose up, - nose down; or None."""
    try:
        tf = _lookup_cached(buffer, target, source)
    except Exception:
        return None
    q = tf.transform.rotation
    xz = 2 * (q.x * q.z - q.w * q.y)       # the body x axis' z component
    return math.asin(max(-1.0, min(1.0, xz)))


def make_pose(x, y, yaw, z=0.0):
    p = Pose()
    p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
    qx, qy, qz, qw = yaw_to_quat(yaw)
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = qx, qy, qz, qw
    return p


def make_pose_stamped(frame, stamp, x, y, yaw):
    ps = PoseStamped()
    ps.header.frame_id = frame
    ps.header.stamp = stamp
    ps.pose = make_pose(x, y, yaw)
    return ps


def pose_xyyaw(pose):
    q = pose.orientation
    return pose.position.x, pose.position.y, quat_to_yaw(q.x, q.y, q.z, q.w)


def to_robot_frame(robot, target):
    """Error of `target` (x, y, yaw) expressed in the `robot` (x, y, yaw) frame."""
    dx, dy = target[0] - robot[0], target[1] - robot[1]
    c, s = math.cos(robot[2]), math.sin(robot[2])
    from .geometry import wrap_angle
    return c * dx + s * dy, -s * dx + c * dy, wrap_angle(target[2] - robot[2])


def init_keep_context_on_signal():
    """rclpy.init() without rclpy's SIGINT handler, and SIGTERM turned into KeyboardInterrupt.

    rclpy's own handler shuts the context down on Ctrl-C before our `finally` runs, so a last
    /simple_cmd (Exit AI) could no longer be published. With this, Ctrl-C and `ros2 launch`'s
    SIGINT/SIGTERM raise KeyboardInterrupt in the main thread with the context still alive; the
    caller must call rclpy.try_shutdown() itself at the end."""
    import signal

    import rclpy
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init()     # older rclpy: falls back to the default handlers

    def _term(*_):
        raise KeyboardInterrupt
    try:
        signal.signal(signal.SIGTERM, _term)
        signal.signal(signal.SIGINT, signal.default_int_handler)
    except ValueError:
        pass             # not the main thread (tests)
