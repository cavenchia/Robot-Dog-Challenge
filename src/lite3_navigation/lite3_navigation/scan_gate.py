"""scan_gate: /scan -> /scan_slam, held back while a crossing asks for it.

  ros2 run lite3_navigation scan_gate

slam_toolbox's pause_new_measurements did not hold the map still: in Gazebo (2026-11-13,
4x6b_boards rounds 166-170) 30 of 42 LOCALISATION JUMPs came while the crossing manager had
SLAM "paused", and a recorded run showed map -> odom moving every ~1.5 s through the curtain
with the pause answered. So SLAM gets its scans through this gate instead, and the crossing
manager closes it on /slam/hold (std_msgs/Bool, latched) from the square-up until the dog is
back on the floor. map -> odom then stays where it was (odometry carries the dog through) and
SLAM re-aligns from the first scans after, from a level dog on flat floor.

slam_toolbox stamps map -> odom with the last scan's time, so with no scans its TF goes stale
and every lookup at "now" fails: the square-up froze "obstacle not in view" for its whole 25 s
(round 172). While held, this node republishes the held map -> odom with fresh stamps (the
same value slam_toolbox keeps publishing, so the two never disagree).

Round 174 (2026-11-13): holding scans moved the jumps rather than removing them. Nearly every
LOCALISATION JUMP came within 1 s of the release, and a 49 s hold through a curtain chain ended
in a 2.05 m / 24 deg snap (545): odometry drifted while held and the scan matcher could not
bring a 2 m-old pose back. So the default mode is now "near_cut": while held, scans still go
through but every return closer than near_cut m (the curtain cloth, handrails, the cell being
stepped through) is blanked out, so SLAM keeps tracking on the far walls with no backlog to
catch up on. mode "drop" is the old behaviour.

Parameters: mode (near_cut | drop), near_cut (m, 1.2), hold_timeout (s, 120): a hold left on
longer than this opens the gate anyway, so a
crashed crossing can't leave SLAM blind for the rest of the run. map_frame / odom_frame.
"""

import time

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.time import Time
import tf2_ros
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


def cut_near(ranges, near):
    """ranges with every return closer than near replaced by inf (no return)."""
    return [r if not (r < near) else float('inf') for r in ranges]


def gate_open(hold, since, now, timeout):
    """True when scans go through: no hold, or a hold older than timeout s."""
    return not hold or (since is not None and now - since > timeout)


class ScanGate(Node):
    def __init__(self):
        super().__init__('scan_gate')
        self.timeout = float(self.declare_parameter('hold_timeout', 120.0).value)
        self.mode = str(self.declare_parameter('mode', 'near_cut').value)
        self.near = float(self.declare_parameter('near_cut', 1.2).value)
        self.hold, self.since, self.dropped, self.warned = False, None, 0, False
        self.pub = self.create_publisher(LaserScan, 'scan_out', qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan_in', self.on_scan, qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Bool, '/slam/hold', self.on_hold, latched)
        self.map = self.declare_parameter('map_frame', 'map').value
        self.odom = self.declare_parameter('odom_frame', 'odom').value
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.tf_pub = tf2_ros.TransformBroadcaster(self)
        self.held_tf = None
        self.create_timer(0.05, self.republish)

    def republish(self):
        """While held: the frozen map -> odom with a fresh stamp."""
        if self.mode != 'drop' or not self.hold or self.held_tf is None or \
                gate_open(self.hold, self.since, time.monotonic(), self.timeout):
            return
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = self.map, self.odom
        t.header.stamp = self.get_clock().now().to_msg()
        t.transform = self.held_tf
        self.tf_pub.sendTransform(t)

    def on_hold(self, m):
        if bool(m.data) == self.hold:
            return
        self.hold = bool(m.data)
        self.since = time.monotonic() if self.hold else None
        self.held_tf = None
        if self.hold and self.mode == 'drop':
            try:
                self.held_tf = self.buffer.lookup_transform(self.map, self.odom, Time()).transform
            except Exception as e:
                self.get_logger().warn(f'no {self.map} -> {self.odom} to hold: {e!r}')
        self.warned = False
        if self.mode == 'drop':
            self.get_logger().info('SLAM scans held' if self.hold else
                                   f'SLAM scans flowing again ({self.dropped} held back)')
        else:
            self.get_logger().info(f'SLAM scans held: near returns (< {self.near:.1f} m) cut'
                                   if self.hold else
                                   f'SLAM scans flowing again ({self.dropped} cut)')
        self.dropped = 0

    def on_scan(self, m):
        if gate_open(self.hold, self.since, time.monotonic(), self.timeout):
            if self.hold and not self.warned:
                self.warned = True
                self.get_logger().warn(f'hold on for over {self.timeout:.0f} s: letting scans '
                                       'through')
            self.pub.publish(m)
        elif self.mode == 'drop':
            self.dropped += 1
        else:
            m.ranges = cut_near(m.ranges, self.near)
            self.dropped += 1
            self.pub.publish(m)


def main():
    rclpy.init()
    node = ScanGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
