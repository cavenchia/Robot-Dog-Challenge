"""Publish base_link -> base_flat for every odom -> base_link (see flat_frame.py for why).

  ros2 run lite3_navigation flat_base
  ros2 run lite3_navigation flat_base --ros-args -p flat_z:=0.0

Parameters: odom_frame (odom), robot_frame (base_link), flat_frame (base_flat), flat_z (z of
base_flat in odom, 0.0: then map and odom share z), fallback_rate (Hz, 20).

Normally it copies the stamp of each odom -> base_link it sees on /tf, so base_flat exists at
exactly the times base_link does. If odom -> base_link is not a single /tf transform (a chain,
or a parent other than odom) it falls back to looking the chain up at fallback_rate.
"""

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
import tf2_ros

from .flat_frame import flat_child


class FlatBase(Node):
    def __init__(self):
        super().__init__('flat_base')
        d = self.declare_parameter
        self.odom = d('odom_frame', 'odom').value
        self.robot = d('robot_frame', 'base_link').value
        self.flat = d('flat_frame', 'base_flat').value
        self.flat_z = float(d('flat_z', 0.0).value)
        rate = float(d('fallback_rate', 20.0).value)
        self.pub = tf2_ros.TransformBroadcaster(self)
        self.direct = False
        self.last_stamp = None
        qos = QoSProfile(depth=100, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(TFMessage, '/tf', self.on_tf, qos)
        self.buffer = tf2_ros.Buffer(cache_time=Duration(seconds=5.0))
        self.listener = None
        self.start = self.get_clock().now()
        self.create_timer(1.0 / rate, self.fallback)
        self.get_logger().info(f'{self.robot} -> {self.flat}: {self.robot} on {self.odom} z = '
                               f'{self.flat_z}, yaw only')

    def publish(self, stamp, t, q):
        tr, rot = flat_child(t, q, self.flat_z)
        m = TransformStamped()
        m.header.stamp = stamp
        m.header.frame_id = self.robot
        m.child_frame_id = self.flat
        m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = tr
        (m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z,
         m.transform.rotation.w) = rot
        self.pub.sendTransform(m)

    def on_tf(self, msg):
        for tf in msg.transforms:
            if tf.header.frame_id.lstrip('/') != self.odom or \
                    tf.child_frame_id.lstrip('/') != self.robot:
                continue
            if not self.direct:
                self.direct = True
                self.get_logger().info(f'{self.odom} -> {self.robot} is on /tf: following it')
            tr, ro = tf.transform.translation, tf.transform.rotation
            self.publish(tf.header.stamp, (tr.x, tr.y, tr.z), (ro.x, ro.y, ro.z, ro.w))

    def fallback(self):
        if self.direct:
            return
        if self.listener is None:
            if (self.get_clock().now() - self.start).nanoseconds < 3e9:
                return
            self.get_logger().warn(f'no {self.odom} -> {self.robot} on /tf after 3 s: '
                                   'looking the chain up instead')
            self.listener = tf2_ros.TransformListener(self.buffer, self)
            return
        try:
            tf = self.buffer.lookup_transform(self.odom, self.robot, Time())
        except tf2_ros.TransformException:
            return
        stamp = Time.from_msg(tf.header.stamp)
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return
        self.last_stamp = stamp
        tr, ro = tf.transform.translation, tf.transform.rotation
        self.publish(tf.header.stamp, (tr.x, tr.y, tr.z), (ro.x, ro.y, ro.z, ro.w))


def main():
    rclpy.init()
    node = FlatBase()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
