"""live_nav2: the fake_nav2 planner/controller, but planning on what the sensors have seen.

fake_nav2 plans on the ground-truth heightfield. This one starts with an empty map and marks
cells from the Mid-360 and Gemini clouds (transformed to map with the robot's own TF, so leg
odometry drift smears the map like it would without AMCL). That is what a Nav2 costmap with a
voxel/obstacle layer on both sensors does, and it shows the Mid-360 blind spot: from ~0.45 m up,
its -7 deg lower edge only reaches the floor ~3.7 m away, so the 15 cm stair edge and the
10 cm box rim close to the dog are only seen by the Gemini.

Unseen space is free (Nav2's track_unknown_space: false). Marks never clear: the course is static.
"""

import math
import time

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2

from lite3_crossing_sim import fake_nav2
from lite3_crossing_sim.fake_nav2 import FakeNav2
from lite3_obstacle_crossing.ros_utils import cloud_to_xyz, transform_points


class LiveGrid:
    """Same interface as lite3_crossing_sim World as far as plan_path / blocked use it."""

    def __init__(self, xmin=-8.0, xmax=10.0, ymin=-8.0, ymax=8.0, res=0.05, min_hits=3,
                 obstacle_z=0.04, max_z=1.6):
        self.xmin, self.ymin, self.res = xmin, ymin, res
        self.nx = int(round((xmax - xmin) / res))
        self.ny = int(round((ymax - ymin) / res))
        self.hits = np.zeros((self.nx, self.ny), dtype=np.int32)
        self.zmax = np.zeros((self.nx, self.ny), dtype=np.float32)
        self.min_hits, self.obstacle_z, self.max_z = min_hits, obstacle_z, max_z
        self.h = np.zeros((self.nx, self.ny), dtype=np.float32)

    def add(self, pts, robot_xy, self_radius=0.45):
        """pts (N,3) in map. Points above obstacle_z (floor at z=0) mark their cell."""
        if not len(pts):
            return
        keep = (pts[:, 2] > self.obstacle_z) & (pts[:, 2] < self.max_z)
        d2 = (pts[:, 0] - robot_xy[0]) ** 2 + (pts[:, 1] - robot_xy[1]) ** 2
        keep &= d2 > self_radius ** 2
        p = pts[keep]
        i = np.floor((p[:, 0] - self.xmin) / self.res).astype(int)
        j = np.floor((p[:, 1] - self.ymin) / self.res).astype(int)
        ok = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        i, j, z = i[ok], j[ok], p[ok, 2]
        np.add.at(self.hits, (i, j), 1)
        np.maximum.at(self.zmax, (i, j), z.astype(np.float32))
        self.h = np.where(self.hits >= self.min_hits, self.zmax, 0.0).astype(np.float32)

    def height(self, x, y):
        i = np.floor((np.asarray(x) - self.xmin) / self.res).astype(int)
        j = np.floor((np.asarray(y) - self.ymin) / self.res).astype(int)
        inside = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        return np.where(inside, self.h[np.clip(i, 0, self.nx - 1), np.clip(j, 0, self.ny - 1)], 0.0)


class LiveNav2(FakeNav2):

    def __init__(self):
        super().__init__()
        # time each plan (fake_nav2.execute calls the module-level plan_path)
        plan = fake_nav2.plan_path

        def timed_plan(world, start, goal, inflate):
            t0 = time.monotonic()
            path = plan(world, start, goal, inflate)
            self.get_logger().info(f'plan ({start[0]:.2f},{start[1]:.2f}) -> ({goal[0]:.2f},'
                                   f'{goal[1]:.2f}): {"no path" if not path else len(path)} '
                                   f'in {time.monotonic() - t0:.2f} s')
            return path
        fake_nav2.plan_path = timed_plan
        self.declare_parameter('cloud_topics', ['/livox/points', '/camera/depth/points'])
        self.declare_parameter('cloud_rate', 2.0)      # Hz per topic folded into the map
        self.world = LiveGrid()
        self.last = {}
        self.period = 1.0 / self.get_parameter('cloud_rate').value
        for topic in self.get_parameter('cloud_topics').value:
            self.create_subscription(PointCloud2, topic, lambda m, t=topic: self.on_cloud(m, t),
                                     qos_profile_sensor_data)
        self.declare_parameter('dump_dir', '')         # debug: save the grid here (npy) every second
        self.grid_pub = self.create_publisher(OccupancyGrid, '~/costmap', 1)
        self.create_timer(1.0, self.publish_grid)
        self.get_logger().info('planning on live clouds: '
                               f'{self.get_parameter("cloud_topics").value}')

    def on_cloud(self, msg, topic):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last.get(topic, 0.0) < self.period:
            return
        try:
            tf = self.buf.lookup_transform('map', msg.header.frame_id, Time.from_msg(msg.header.stamp))
            rtf = self.buf.lookup_transform('map', 'base_link', Time())
        except Exception:
            return
        self.last[topic] = now
        # don't map while tilted on an obstacle: a pitched cloud paints the floor as obstacle
        q = rtf.transform.rotation
        tilt = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        if max(abs(tilt), abs(roll)) > math.radians(4) or rtf.transform.translation.z > 0.34:
            return
        pts = transform_points(cloud_to_xyz(msg, 40000), tf)
        self.world.add(pts, (rtf.transform.translation.x, rtf.transform.translation.y))


    def publish_grid(self):
        """The marked cells as an OccupancyGrid (map frame) for RViz: 100 = obstacle."""
        w = self.world
        g = OccupancyGrid()
        g.header.frame_id = 'map'
        g.header.stamp = self.get_clock().now().to_msg()
        g.info.resolution = float(w.res)
        g.info.width, g.info.height = w.nx, w.ny
        g.info.origin.position.x, g.info.origin.position.y = float(w.xmin), float(w.ymin)
        g.info.origin.orientation.w = 1.0
        # OccupancyGrid is row-major in y; our array is [x, y]
        g.data = np.where(w.h.T > w.obstacle_z, 100, 0).astype(np.int8).ravel().tolist()
        self.grid_pub.publish(g)
        d = self.get_parameter('dump_dir').value
        if d:
            np.save(f'{d}/live_grid.npy', w.h)


def main():
    rclpy.init()
    node = LiveNav2()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
