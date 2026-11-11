"""Let Nav2 plan and walk through low terrain cells the detector has confirmed (caven 2026-11-11).

Nav2's costmaps mark every point 8-80 cm above the floor, so a terrain cell's blocks, slats or
ramps are walls to it: it could not plan past one, nor away from one the dog stood on ("start in
lethal space"), and crossings timed out (4x6 rounds 30-44). This node sits between the sensors and
Nav2 (costmaps and collision monitor):

  /livox/points, /camera/depth/points  ->  /lite3_nav/gated/livox, /lite3_nav/gated/camera

Points inside a confirmed track of a passable type (terrain_cell, terrain_blocks, terrain_triangles,
course_step; not stairs, curtain or unknown) and lower than `max_height` above the floor are left
out; everything else (the cell's side walls above that height, the walls round it, whatever stands
on it) passes unchanged. The detector leaves those types out of /obstacles/footprints too.

While the dog is on or about to step onto such a cell, Nav2's speed is capped (`speed_limit`).
"""

import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
import tf2_ros

from lite3_obstacle_msgs.msg import ObstacleArray

from .ros_utils import quat_to_matrix

try:
    from nav2_msgs.msg import SpeedLimit
    from nav2_msgs.srv import ClearEntireCostmap
except ImportError:                  # the cloud test stand-in has neither
    SpeedLimit = ClearEntireCostmap = None

PASSABLE = ['terrain_cell', 'terrain_blocks', 'terrain_triangles', 'course_step']
EXTENT = {'terrain_cell': 1.1, 'terrain_blocks': 1.1, 'terrain_triangles': 1.1,
          'course_step': 0.0}


def regions_from(obstacles, passable, margin_in=0.03, pad_ends=0.08):
    """(x, y, yaw, u0, u1, half_width) per confirmed passable track: entry face pose, the
    along-track span (from just before the entry face to just past the far edge) and the half
    width short of the side walls."""
    out = []
    for o in obstacles:
        if not o.confirmed or o.type not in passable:
            continue
        p = o.entry_pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        depth = max(o.depth, EXTENT.get(o.type, 0.0))
        hw = max(0.1, o.face_width / 2 - margin_in)
        out.append((p.position.x, p.position.y, yaw, -pad_ends, depth + pad_ends, hw))
    return out


def gate_mask(xyz_map, regions, floor_z, max_height):
    """True for points to keep (xyz in the map frame)."""
    keep = np.ones(len(xyz_map), dtype=bool)
    low = xyz_map[:, 2] < floor_z + max_height
    if not low.any():
        return keep
    for x, y, yaw, u0, u1, hw in regions:
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = xyz_map[:, 0] - x, xyz_map[:, 1] - y
        u = c * dx + s * dy
        v = -s * dx + c * dy
        keep &= ~(low & (u > u0) & (u < u1) & (np.abs(v) < hw))
    return keep


def robot_near(robot, regions, ahead=0.35):
    """The dog (x, y, yaw) on a region or within `ahead` of one."""
    rx, ry, ryaw = robot
    for x, y, yaw, u0, u1, hw in regions:
        for d in (0.0, ahead):
            px, py = rx + d * math.cos(ryaw), ry + d * math.sin(ryaw)
            c, s = math.cos(yaw), math.sin(yaw)
            u = c * (px - x) + s * (py - y)
            v = -s * (px - x) + c * (py - y)
            if u0 - 0.1 < u < u1 + 0.1 and abs(v) < hw + 0.1:
                return True
    return False


class TerrainGate(Node):
    def __init__(self):
        super().__init__('terrain_gate')
        self.declare_parameter('inputs', ['/livox/points', '/camera/depth/points'])
        self.declare_parameter('outputs', ['/lite3_nav/gated/livox', '/lite3_nav/gated/camera'])
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('floor_z', 0.0)           # floor in the map frame (odom_floor_z)
        # course base 10 cm + the highest cell bump (triangles 22 cm) is 32 cm: below 38 cm a
        # point over a passable cell is the cell itself; the side walls (55-70 cm) stay
        self.declare_parameter('max_height', 0.38)
        self.declare_parameter('passable_types', PASSABLE)
        self.declare_parameter('max_rate', 10.0)          # Hz per cloud
        self.declare_parameter('terrain_speed', 0.20)     # m/s cap on and next to a cell
        # Leaving points out of a cloud doesn't unmark what the costmaps marked over a cell
        # before it was confirmed, so each newly confirmed cell clears both costmaps (the global
        # one keeps the walls in its SLAM static layer, the detector re-sends its footprints and
        # the sensors re-mark the rest within a second). At most this often (s):
        self.declare_parameter('clear_period', 3.0)
        gp = self.get_parameter
        self.frame = gp('global_frame').value
        self.robot_frame = gp('robot_frame').value
        self.floor_z = gp('floor_z').value
        self.max_h = gp('max_height').value
        self.passable = set(gp('passable_types').value)
        self.min_period = 1.0 / max(0.5, gp('max_rate').value)
        self.speed = gp('terrain_speed').value
        self.regions = []
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(ObstacleArray, '/obstacles', self.on_obstacles, 10)
        self.pubs = {}
        self.last = {}
        for i, o in zip(gp('inputs').value, gp('outputs').value):
            self.pubs[i] = self.create_publisher(PointCloud2, o, qos_profile_sensor_data)
            self.last[i] = 0.0
            self.create_subscription(PointCloud2, i, lambda m, t=i: self.on_cloud(t, m),
                                     qos_profile_sensor_data)
        self.clear_period = gp('clear_period').value
        self.known_ids = set()
        self.pending_clear = False
        self.last_clear = 0.0
        self.clearers = [self.create_client(ClearEntireCostmap, n) for n in (
            '/global_costmap/clear_entirely_global_costmap',
            '/local_costmap/clear_entirely_local_costmap')] if ClearEntireCostmap else []
        self.limit_pub = self.create_publisher(SpeedLimit, 'speed_limit', 10) \
            if SpeedLimit else None
        self.limited = None
        self.create_timer(0.2, self.tick)

    def on_obstacles(self, msg):
        if msg.header.frame_id and msg.header.frame_id != self.frame:
            self.get_logger().warn(f'/obstacles in {msg.header.frame_id}, expected {self.frame}',
                                   throttle_duration_sec=10.0)
        self.regions = regions_from(msg.obstacles, self.passable)
        ids = {o.id for o in msg.obstacles if o.confirmed and o.type in self.passable}
        if ids - self.known_ids:
            self.pending_clear = True
        self.known_ids |= ids

    def on_cloud(self, topic, msg):
        now = time.monotonic()
        if now - self.last[topic] < self.min_period:
            return
        self.last[topic] = now
        if not self.regions or msg.width * msg.height == 0:
            self.pubs[topic].publish(msg)
            return
        try:
            tf = self.tf_buffer.lookup_transform(self.frame, msg.header.frame_id, Time())
        except Exception:
            # no map yet: nothing confirmed can be placed, pass the cloud on unchanged
            self.pubs[topic].publish(msg)
            return
        offs = {f.name: f.offset for f in msg.fields}
        if not all(k in offs for k in 'xyz'):
            self.pubs[topic].publish(msg)
            return
        n = msg.width * msg.height
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(n, msg.point_step)
        dt = np.dtype('>f4' if msg.is_bigendian else '<f4')
        xyz = np.stack([raw[:, offs[k]:offs[k] + 4].copy().view(dt).ravel() for k in 'xyz'],
                       axis=1).astype(np.float64)
        t = tf.transform.translation
        q = tf.transform.rotation
        R = quat_to_matrix(q.x, q.y, q.z, q.w)
        pm = xyz @ R.T + np.array([t.x, t.y, t.z])
        keep = gate_mask(pm, self.regions, self.floor_z, self.max_h)
        keep |= ~np.isfinite(pm).all(axis=1)          # NaNs: as they came
        if keep.all():
            self.pubs[topic].publish(msg)
            return
        out = PointCloud2()
        out.header = msg.header
        out.height, out.width = 1, int(keep.sum())
        out.fields = msg.fields
        out.is_bigendian = msg.is_bigendian
        out.point_step = msg.point_step
        out.row_step = msg.point_step * out.width
        out.is_dense = msg.is_dense
        out.data = raw[keep].tobytes()
        self.pubs[topic].publish(out)

    def tick(self):
        now = time.monotonic()
        if self.pending_clear and now - self.last_clear > self.clear_period:
            self.pending_clear = False
            self.last_clear = now
            for c in self.clearers:
                if c.service_is_ready():
                    c.call_async(ClearEntireCostmap.Request())
            self.get_logger().info('new passable cell: clearing the costmaps')
        if self.limit_pub is None:
            return
        on = False
        if self.regions:
            try:
                tf = self.tf_buffer.lookup_transform(self.frame, self.robot_frame, Time())
                q = tf.transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                on = robot_near((tf.transform.translation.x, tf.transform.translation.y, yaw),
                                self.regions)
            except Exception:
                on = False
        # every tick, not only on a change: a restarted controller would miss a one-off message
        self.limited = on
        m = SpeedLimit()
        m.header.frame_id = self.frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.percentage = False
        m.speed_limit = float(self.speed) if on else 0.0      # 0: no limit
        self.limit_pub.publish(m)


def main():
    rclpy.init()
    node = TerrainGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
