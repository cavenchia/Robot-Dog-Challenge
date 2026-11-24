"""odom_level: the FAST-LIO odom relay with its z held on the hall floor (opt-in, 2026-11-22).

On the real dog (course_1254, 2026-11-22) FAST-LIO on the body IMU let z sink 5-15 cm on each
step down off a ~20 cm box tile: -0.07 m before the pipe tile, -0.22 m right after stepping back
down to the same floor, -0.23 to -0.27 m at the end. Every height downstream is measured from
the launch floor (costmap obstacle band, SLAM scan slice, the mission's raised()), so a 20 cm
sink hides a 20 cm box from Nav2 and puts the SLAM slice over the 55 cm walls.

This node does the lab odom_relay's job for robot.launch.py fastlio_imu:=body (FAST-LIO reports
base_link in its world frame, identity mount): /fastlio/odometry -> /odom and odom -> base_link
on /tf. It also measures the hall floor from the LiDAR. Each scan is placed in the world with the
latest FAST-LIO pose and the fixed base_link -> livox_frame mount. The floor is the lowest dense
2 cm height band 0.6-2.5 m around the dog (the hall floor is the lowest surface on the course;
box tops are higher). The difference between that floor and odom_floor_z is FAST-LIO's z drift,
and it is taken off z in what this node publishes. Only level scans count (tilt under 5 deg),
and a change over 8 cm needs 10 scans in a row that agree.

  robot.launch.py fastlio_imu:=body floor_level:=true

The estimator below has no ROS imports (unit tested in test/test_odom_level.py).
"""

import math

import numpy as np

# base_link -> livox_frame (config/fastlio_body_imu.yaml extrinsic_R / extrinsic_T)
MOUNT_R = np.array([[0.96566, 0.0, 0.25981],
                    [0.0, 1.0, 0.0],
                    [-0.25981, 0.0, 0.96566]])
MOUNT_T = np.array([0.187, 0.0, 0.125])


def quat_matrix(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt_of(R):
    """Angle between the body's up axis and the world's up (rad)."""
    return math.acos(max(-1.0, min(1.0, float(R[2, 2]))))


def floor_height(world, robot, ring=(0.6, 2.5), depth=1.2, bin_m=0.02, min_count=20,
                 share=0.2):
    """The hall floor's z under the dog: the lowest 2 cm band with min_count points and at least
    `share` of the densest band, among the points (N x 3, world) 0.6-2.5 m from robot (x, y, z)
    and less than `depth` below it. The median z of that band's points, or None."""
    if world is None or len(world) == 0:
        return None
    d = np.hypot(world[:, 0] - robot[0], world[:, 1] - robot[1])
    z = world[:, 2]
    sel = (d >= ring[0]) & (d <= ring[1]) & (z < robot[2]) & (z > robot[2] - depth) & \
        np.isfinite(z)
    z = z[sel]
    if len(z) < min_count:
        return None
    lo = robot[2] - depth
    counts, edges = np.histogram(z, bins=int(round(depth / bin_m)), range=(lo, robot[2]))
    need = max(min_count, share * counts.max())
    idx = np.nonzero(counts >= need)[0]
    if len(idx) == 0:
        return None
    k = int(idx[0])
    band = z[(z >= edges[k] - bin_m / 2) & (z < edges[k + 1] + bin_m / 2)]
    return float(np.median(band))


class DriftFilter:
    """FAST-LIO's z drift from floor estimates: small changes smoothed, a jump over `jump` m
    only once `hold` estimates in a row agree within `agree` m."""

    def __init__(self, alpha=0.2, jump=0.08, hold=10, agree=0.03, limit=0.6):
        self.alpha, self.jump, self.hold, self.agree, self.limit = alpha, jump, hold, agree, limit
        self.drift = 0.0
        self.pending = []

    def update(self, est):
        est = max(-self.limit, min(self.limit, est))
        if abs(est - self.drift) <= self.jump:
            self.pending = []
            self.drift += self.alpha * (est - self.drift)
            return self.drift
        if self.pending and abs(est - self.pending[-1]) > self.agree:
            self.pending = []
        self.pending.append(est)
        if len(self.pending) >= self.hold:
            self.drift = float(np.median(self.pending))
            self.pending = []
        return self.drift


def xyz_of(msg):
    off = {f.name: f.offset for f in msg.fields}
    if not all(k in off for k in 'xyz') or msg.point_step == 0:
        return None
    rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, msg.point_step)
    cols = [rows[:, off[k]:off[k] + 4].copy().view(np.float32).ravel() for k in 'xyz']
    return np.stack(cols, axis=1).astype(np.float64)


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Float32
    import tf2_ros

    class OdomLevel(Node):
        def __init__(self):
            super().__init__('odom_level')
            self.declare_parameter('input_topic', '/fastlio/odometry')
            self.declare_parameter('output_topic', '/odom')
            self.declare_parameter('odom_frame', 'odom')
            self.declare_parameter('base_frame', 'base_link')
            self.declare_parameter('cloud_topic', '/lite3_nav/relay/livox')
            self.declare_parameter('odom_floor_z', -0.365)
            self.declare_parameter('correct', True)
            gp = lambda n: self.get_parameter(n).value  # noqa: E731
            self.odom_frame, self.base_frame = gp('odom_frame'), gp('base_frame')
            self.floor0 = float(gp('odom_floor_z'))
            self.correct = bool(gp('correct'))
            self.filter = DriftFilter()
            self.pose = None                    # (R, t) of the latest odometry, uncorrected
            self.tfb = tf2_ros.TransformBroadcaster(self)
            self.tf_buf = tf2_ros.Buffer()
            self.tf_l = tf2_ros.TransformListener(self.tf_buf, self)
            self.mounts = {}                    # cloud frame -> (R, T) into base_link, static
            self.pub = self.create_publisher(Odometry, gp('output_topic'), 10)
            self.drift_pub = self.create_publisher(Float32, '/lite3_nav/odom_z_drift', 10)
            self.create_subscription(Odometry, gp('input_topic'), self.on_odom, 50)
            self.create_subscription(PointCloud2, gp('cloud_topic'), self.on_cloud,
                                     qos_profile_sensor_data)
            self.get_logger().info(f'{gp("input_topic")} -> {gp("output_topic")} and '
                                   f'{self.odom_frame} -> {self.base_frame}, z held on the hall '
                                   f'floor from {gp("cloud_topic")} (floor at '
                                   f'{self.floor0:+.3f} m, correct={self.correct})')

        def on_odom(self, msg):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            self.pose = (quat_matrix(q.x, q.y, q.z, q.w), np.array([p.x, p.y, p.z]))
            out = Odometry()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = self.odom_frame
            out.child_frame_id = self.base_frame
            out.pose = msg.pose
            out.twist = msg.twist
            dz = self.filter.drift if self.correct else 0.0
            out.pose.pose.position.z = p.z - dz
            self.pub.publish(out)
            t = TransformStamped()
            t.header = out.header
            t.child_frame_id = self.base_frame
            t.transform.translation.x = p.x
            t.transform.translation.y = p.y
            t.transform.translation.z = p.z - dz
            t.transform.rotation = q
            self.tfb.sendTransform(t)

        def mount(self, frame):
            """The cloud frame in base_link from /tf (static), looked up once; the FAST-LIO
            extrinsic for livox_frame until /tf has it."""
            if frame == self.base_frame:
                return np.eye(3), np.zeros(3)
            if frame not in self.mounts:
                from rclpy.time import Time
                try:
                    tr = self.tf_buf.lookup_transform(self.base_frame, frame, Time()).transform
                except Exception:  # noqa: BLE001 (tf2 raises several types)
                    return (MOUNT_R, MOUNT_T) if frame == 'livox_frame' else None
                q, v = tr.rotation, tr.translation
                self.mounts[frame] = (quat_matrix(q.x, q.y, q.z, q.w),
                                      np.array([v.x, v.y, v.z]))
                self.get_logger().info(f'cloud frame {frame} in {self.base_frame}: '
                                       f'{self.mounts[frame][1].round(3).tolist()}')
            return self.mounts[frame]

        def on_cloud(self, msg):
            if self.pose is None:
                return
            m = self.mount(msg.header.frame_id)
            if m is None:
                return
            R, t = self.pose
            if tilt_of(R) > math.radians(5.0):
                return                          # level scans only
            xyz = xyz_of(msg)
            if xyz is None:
                return
            world = (xyz @ m[0].T + m[1]) @ R.T + t
            floor = floor_height(world, t)
            if floor is None:
                return
            before = self.filter.drift
            drift = self.filter.update(floor - self.floor0)
            if abs(drift - before) > 0.05:
                self.get_logger().info(f'odom z drift now {drift:+.3f} m (floor read '
                                       f'{floor:+.3f} m, launch floor {self.floor0:+.3f} m)')
            self.drift_pub.publish(Float32(data=float(drift)))

    rclpy.init()
    node = OdomLevel()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
