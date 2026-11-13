"""loc_guard: spot SLAM delocalisation mid-run (caven 2026-11-12: another team's map jumped
mid-run).

  ros2 run lite3_navigation loc_guard

Watches map -> odom (slam_toolbox's correction) at `rate` Hz. Odometry is smooth, so a real
correction moves map -> odom by centimetres between updates; a jump of more than jump_dist m
(0.5) or jump_deg deg (15) at once is a scan match gone wrong. In the sim slam_toolbox corrects
by 0.2-0.65 m now and then on the terrain cells (4x6b_boards round 142: 4-12 a run at 0.2 m),
so 0.2 m stopped the dog every few seconds. Each jump is logged loudly and published on
/localization/jump (std_msgs/String, JSON):

  {"t": 123.4, "dx": 0.31, "dy": -0.05, "dyaw_deg": 12.0, "dist": 0.31}

The mission stops and stands still for loc_settle s on it (at most once per 20 s), so SLAM
matches from a still robot before it moves on (mission_runner.on_loc_jump). test_loc_guard
injects jumps. Thresholds are parameters, to tune on the dog from rosbags.
"""

import json
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
import tf2_ros


def yaw_of(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def tf_jump(prev, cur, jump_dist=0.20, jump_deg=10.0):
    """prev, cur: (x, y, yaw) of map -> odom. The jump as a dict if either limit is passed,
    else None."""
    if prev is None or cur is None:
        return None
    dx, dy = cur[0] - prev[0], cur[1] - prev[1]
    dyaw = math.degrees(math.atan2(math.sin(cur[2] - prev[2]), math.cos(cur[2] - prev[2])))
    dist = math.hypot(dx, dy)
    if dist > jump_dist or abs(dyaw) > jump_deg:
        return dict(dx=round(dx, 3), dy=round(dy, 3), dyaw_deg=round(dyaw, 1),
                    dist=round(dist, 3))
    return None


class LocGuard(Node):
    def __init__(self):
        super().__init__('loc_guard')
        d = self.declare_parameter
        self.map = d('map_frame', 'map').value
        self.odom = d('odom_frame', 'odom').value
        d('jump_dist', 0.50)
        d('jump_deg', 15.0)
        rate = float(d('rate', 10.0).value)
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.pub = self.create_publisher(String, '/localization/jump', 10)
        self.prev = None
        self.t0 = self.get_clock().now()
        self.jumps = 0
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(f'watching {self.map} -> {self.odom} for jumps')

    def tick(self):
        try:
            t = self.buffer.lookup_transform(self.map, self.odom, Time())
        except Exception:
            return
        tr, r = t.transform.translation, t.transform.rotation
        cur = (tr.x, tr.y, yaw_of((r.x, r.y, r.z, r.w)))
        j = tf_jump(self.prev, cur, self.get_parameter('jump_dist').value,
                    self.get_parameter('jump_deg').value)
        self.prev = cur
        if j is None:
            return
        self.jumps += 1
        j['t'] = round((self.get_clock().now() - self.t0).nanoseconds * 1e-9, 1)
        j['n'] = self.jumps
        self.get_logger().error(
            f'LOCALISATION JUMP #{self.jumps}: map -> odom moved {j["dist"]:.2f} m, '
            f'{j["dyaw_deg"]:.1f} deg at once')
        self.pub.publish(String(data=json.dumps(j)))


def main():
    rclpy.init()
    node = LocGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
