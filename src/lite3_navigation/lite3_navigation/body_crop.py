"""Cut the dog's own body out of a point cloud for the collision monitor (found on the real dog).

On 2026-11-13 the first Nav2 goal on unit 07 never moved the dog: the controller asked for
0.36 m/s, the smoother passed 0.31 m/s, but collision_monitor published zero (then nothing, after
stop_pub_timeout). Its FootprintApproach zone is the dog's own footprint, so any LiDAR return
off the dog itself (head, LiDAR cage, legs) is a "collision" at t = 0 and every command is
scaled to zero. Gazebo's box dog never returns points from its own body, so the sim never showed
it.

This node republishes a cloud without the points inside a box round the body (base_link frame,
x ahead, z up), and navigation.launch.py points the collision monitor's LiDAR source at it.
The costmaps keep the full cloud (their footprint already clears the body). The depth camera
looks ahead and down from the head and can't see the body, so it is not cropped.

  input  (param)  the cloud the collision monitor would read, e.g. /livox/points
  output (param)  /lite3_nav/cm/livox
  box    (param)  [x_min, x_max, y_min, y_max, z_min, z_max] in base_link, metres
"""

import numpy as np

# Footprint +-0.36 x +-0.23 (nav2_params.yaml) plus ~6 cm; floor (z -0.30) to above the LiDAR cage
DEFAULT_BOX = [-0.42, 0.42, -0.28, 0.28, -0.45, 0.35]


def quat_matrix(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def outside_box(xyz, box, rot=None, trans=None):
    """Mask of the points (N x 3, cloud frame) that lie outside box (base_link) once moved by
    rot/trans (cloud frame -> base_link). NaN points count as outside (kept, as received)."""
    p = xyz if rot is None else xyz @ np.asarray(rot).T + np.asarray(trans)
    x0, x1, y0, y1, z0, z1 = box
    inside = ((p[:, 0] > x0) & (p[:, 0] < x1) & (p[:, 1] > y0) & (p[:, 1] < y1)
              & (p[:, 2] > z0) & (p[:, 2] < z1))
    return ~inside


def xyz_view(data, point_step, offsets):
    """N x 3 float32 array of x, y, z from a PointCloud2 byte buffer."""
    rows = np.frombuffer(data, dtype=np.uint8).reshape(-1, point_step)
    cols = [rows[:, o:o + 4].copy().view(np.float32).ravel() for o in offsets]
    return rows, np.stack(cols, axis=1)


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    import tf2_ros

    class BodyCrop(Node):
        def __init__(self):
            super().__init__('body_crop')
            self.declare_parameter('input', '/livox/points')
            self.declare_parameter('output', '/lite3_nav/cm/livox')
            self.declare_parameter('base_frame', 'base_link')
            self.declare_parameter('box', DEFAULT_BOX)
            gp = lambda n: self.get_parameter(n).value  # noqa: E731
            self.base, self.box = gp('base_frame'), [float(v) for v in gp('box')]
            self.tf_buf = tf2_ros.Buffer()
            self.tf_l = tf2_ros.TransformListener(self.tf_buf, self)
            self.tf_cache = {}          # sensor mounts are static: look each frame up once
            self.pub = self.create_publisher(PointCloud2, gp('output'), qos_profile_sensor_data)
            self.create_subscription(PointCloud2, gp('input'), self.cb, qos_profile_sensor_data)
            self.dropped_total = 0
            self.get_logger().info(f'{gp("input")} -> {gp("output")} without the body box '
                                   f'{self.box} ({self.base})')

        def transform(self, frame):
            if frame == self.base:
                return None, None
            if frame not in self.tf_cache:
                try:
                    t = self.tf_buf.lookup_transform(self.base, frame, Time()).transform
                except Exception as e:  # noqa: BLE001 (tf2 raises several types)
                    self.get_logger().warn(f'no TF {self.base} <- {frame} yet: {e}',
                                           throttle_duration_sec=5.0)
                    return False, False
                q, v = t.rotation, t.translation
                self.tf_cache[frame] = (quat_matrix(q.x, q.y, q.z, q.w),
                                        np.array([v.x, v.y, v.z]))
            return self.tf_cache[frame]

        def cb(self, msg):
            rot, trans = self.transform(msg.header.frame_id)
            if rot is False:
                return                  # no mount TF yet: publish nothing rather than self-hits
            off = {f.name: f.offset for f in msg.fields}
            if not all(k in off for k in 'xyz') or msg.point_step == 0:
                return
            rows, xyz = xyz_view(msg.data, msg.point_step, [off['x'], off['y'], off['z']])
            keep = outside_box(xyz, self.box, rot, trans)
            out = PointCloud2()
            out.header, out.fields = msg.header, msg.fields
            out.is_bigendian, out.point_step = msg.is_bigendian, msg.point_step
            out.is_dense = msg.is_dense
            out.height, out.width = 1, int(keep.sum())
            out.row_step = out.point_step * out.width
            out.data = rows[keep].tobytes()
            self.pub.publish(out)
            n = int((~keep).sum())
            if n:
                self.dropped_total += n
                self.get_logger().info(f'cropping {n} body points per scan', once=True)

    rclpy.init()
    node = BodyCrop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
