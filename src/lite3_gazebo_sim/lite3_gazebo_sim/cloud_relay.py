"""cloud_relay: turns Gazebo's point clouds into what the real drivers publish.

  /lite3/gemini/points  ->  /camera/depth/points  (frame camera_link, like the Orbbec driver's cloud)
  /lite3/mid360/points  ->  /livox/points          (frame livox_frame, like livox_ros_driver2)

Gazebo stamps clouds with sim time and names frames lite3::base_link::gemini. The rest of the
stack runs on wall time (as on the robot), so the relay restamps each cloud with the time it
arrived and sets the frame names the TF tree uses. It also drops NaN/inf returns and anything
closer than the sensor's minimum range.

Gazebo's sensor frames are x forward, y left, z up (not optical), so the Gemini cloud is in
camera_link, which gz_lite3 publishes from base_link with the 25 deg head tilt.
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2

from .sdf_world import GEMINI, MID360


def xyz_cloud(header, pts):
    pts = np.ascontiguousarray(pts, dtype=np.float32)
    msg = PointCloud2(header=header, height=1, width=len(pts), is_bigendian=False, is_dense=True,
                      point_step=12, row_step=12 * len(pts))
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate('xyz')]
    msg.data = pts.tobytes()
    return msg


class CloudRelay(Node):

    def __init__(self):
        super().__init__('cloud_relay')
        self.routes = []
        for src, dst, frame, near in (
                ('/lite3/gemini/points', '/camera/depth/points', 'camera_link', GEMINI['near']),
                ('/lite3/mid360/points', '/livox/points', 'livox_frame', MID360['near'])):
            pub = self.create_publisher(PointCloud2, dst, qos_profile_sensor_data)
            self.create_subscription(
                PointCloud2, src,
                lambda m, p=pub, f=frame, n=near: self.relay(m, p, f, n), qos_profile_sensor_data)
        self.counts = {}
        self.create_timer(10.0, self.report)

    def relay(self, msg, pub, frame, near):
        rec = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        pts = np.column_stack([rec['x'], rec['y'], rec['z']]) if len(rec) else np.zeros((0, 3))
        if len(pts):
            pts = pts[np.isfinite(pts).all(axis=1)]
            pts = pts[np.einsum('ij,ij->i', pts, pts) > near * near]
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame
        pub.publish(xyz_cloud(msg.header, pts))
        self.counts[frame] = self.counts.get(frame, 0) + 1

    def report(self):
        self.get_logger().info(f'clouds relayed in the last 10 s: {self.counts}')
        self.counts = {}


def main():
    rclpy.init()
    node = CloudRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
