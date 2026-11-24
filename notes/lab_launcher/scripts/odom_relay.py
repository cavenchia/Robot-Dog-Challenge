#!/usr/bin/env python3
"""Re-express Fast-LIO odometry as odom -> base_link.

Fast-LIO reports livox_frame relative to lidar_init (its pose at startup).
With M = base_link -> livox_frame (static, looked up once), and lidar_init
placed at M in odom (robot assumed level at startup):

  T_odom_base = M * T_fastlio * M^-1

Publishes:
  /odom                 nav_msgs/Odometry, odom -> base_link
  odom -> base_link     TF (publish_tf)
  odom -> lidar_init    static TF, so Fast-LIO world-frame clouds line up

Fast-LIO does not fill in twist, so it is a finite difference of
consecutive poses, expressed in base_link.
"""

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import (Buffer, StaticTransformBroadcaster, TransformBroadcaster,
                     TransformException, TransformListener)


def quat_to_rot(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rot_to_quat(R):
    """Return (x, y, z, w)."""
    t = np.trace(R)
    if t > 0:
        s = 2.0 * np.sqrt(t + 1.0)
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s,
                (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
    q = np.empty(4)
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return tuple(q)


def rot_to_rotvec(R):
    angle = np.arccos(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if angle < 1e-9:
        return 0.5 * v
    return angle / (2.0 * np.sin(angle)) * v


def make_tf(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def pose_to_mat(pose):
    q = pose.orientation
    return make_tf(quat_to_rot(q.x, q.y, q.z, q.w),
                   [pose.position.x, pose.position.y, pose.position.z])


def transform_to_mat(transform):
    q = transform.rotation
    t = transform.translation
    return make_tf(quat_to_rot(q.x, q.y, q.z, q.w), [t.x, t.y, t.z])


def fill_transform(msg, T):
    msg.translation.x, msg.translation.y, msg.translation.z = T[:3, 3]
    q = msg.rotation
    q.x, q.y, q.z, q.w = rot_to_quat(T[:3, :3])


class OdomRelay(Node):

    def __init__(self):
        super().__init__('odom_relay')
        self.input_topic = self.declare_parameter('input_topic', '/fastlio/odometry').value
        self.output_topic = self.declare_parameter('output_topic', '/odom').value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.lidar_frame = self.declare_parameter('lidar_frame', 'livox_frame').value
        self.lidar_init_frame = self.declare_parameter('lidar_init_frame', 'lidar_init').value
        self.publish_tf = self.declare_parameter('publish_tf', True).value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_broadcaster = StaticTransformBroadcaster(self)

        self.mount = None       # base_link -> livox_frame
        self.mount_inv = None
        self.prev_pose = None   # (stamp_ns, T_odom_base)

        self.odom_pub = self.create_publisher(Odometry, self.output_topic, 20)
        self.create_subscription(Odometry, self.input_topic, self.odom_callback, 20)
        self.lookup_timer = self.create_timer(0.5, self.lookup_mount)

    def lookup_mount(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, self.lidar_frame, Time())
        except TransformException as e:
            self.get_logger().info(
                f'Waiting for {self.base_frame} -> {self.lidar_frame}: {e}',
                throttle_duration_sec=5.0)
            return

        self.mount = transform_to_mat(tf.transform)
        self.mount_inv = np.linalg.inv(self.mount)
        self.lookup_timer.cancel()

        init_tf = TransformStamped()
        init_tf.header.stamp = self.get_clock().now().to_msg()
        init_tf.header.frame_id = self.odom_frame
        init_tf.child_frame_id = self.lidar_init_frame
        fill_transform(init_tf.transform, self.mount)
        self.static_broadcaster.sendTransform(init_tf)

        self.get_logger().info(
            f'Got {self.base_frame} -> {self.lidar_frame}; relaying '
            f'{self.input_topic} -> {self.output_topic}')

    def odom_callback(self, msg):
        if self.mount is None:
            self.get_logger().warn(
                f'Dropping odometry, {self.base_frame} -> {self.lidar_frame} not known yet',
                throttle_duration_sec=5.0)
            return

        T = self.mount @ pose_to_mat(msg.pose.pose) @ self.mount_inv
        stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.odom_frame
        out.child_frame_id = self.base_frame
        p = out.pose.pose.position
        p.x, p.y, p.z = T[:3, 3]
        q = out.pose.pose.orientation
        q.x, q.y, q.z, q.w = rot_to_quat(T[:3, :3])

        # Rotate both 3x3 blocks into the base frame (lever arm ignored).
        R_m = self.mount[:3, :3]
        J = np.kron(np.eye(2), R_m)
        cov = np.array(msg.pose.covariance).reshape(6, 6)
        out.pose.covariance = (J @ cov @ J.T).flatten().tolist()

        if self.prev_pose is not None:
            prev_ns, T_prev = self.prev_pose
            dt = (stamp_ns - prev_ns) * 1e-9
            if dt > 0.0:
                D = np.linalg.inv(T_prev) @ T
                v = D[:3, 3] / dt
                w = rot_to_rotvec(D[:3, :3]) / dt
                tw = out.twist.twist
                tw.linear.x, tw.linear.y, tw.linear.z = v
                tw.angular.x, tw.angular.y, tw.angular.z = w
        self.prev_pose = (stamp_ns, T)

        self.odom_pub.publish(out)

        if self.publish_tf:
            tf = TransformStamped()
            tf.header = out.header
            tf.child_frame_id = self.base_frame
            fill_transform(tf.transform, T)
            self.tf_broadcaster.sendTransform(tf)


def main():
    rclpy.init()
    node = OdomRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
