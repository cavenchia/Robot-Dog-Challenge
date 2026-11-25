"""gz_lite3: the kinematic Lite3 from lite3_crossing_sim, driving a model in Gazebo.

Everything the crossing code talks to is the same as fake_lite3 (/cmd_vel, /simple_cmd, /leg_odom2,
/imu/data, TF map->odom->base_link, /sim/status, gait limits and falls). The difference: it does not
raycast its own depth cloud. It publishes its true pose to Gazebo (/model/lite3/set_pose) so the
simulated Gemini 335 and Mid-360 render real point clouds from the obstacle meshes.

Arena walls (scenario `arena`) are added to the heightfield too, so walking into a wall is a fall.
"""

import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from rclpy.executors import MultiThreadedExecutor

from lite3_crossing_sim.fake_lite3 import FakeLite3, rpy_to_quat

from .sdf_world import MID360_MOUNT


def add_arena(world, arena, height=0.6, t=0.05):
    if not arena:
        return
    x0, x1, y0, y1 = arena['xmin'], arena['xmax'], arena['ymin'], arena['ymax']
    gx, gy = world.gx, world.gy
    outside = (gx < x0) | (gx > x1) | (gy < y0) | (gy > y1)
    near = (gx > x0 - t) & (gx < x1 + t) & (gy > y0 - t) & (gy < y1 + t)
    wall = outside & near
    world.h = np.where(wall, np.maximum(world.h, arena.get('height', height)), world.h).astype(
        np.float32)


class GzLite3(FakeLite3):

    def __init__(self):
        super().__init__()
        self.declare_parameter('arena', '{}')
        add_arena(self.world, json.loads(self.get_parameter('arena').value))
        self.pose_pub = self.create_publisher(Pose, '/model/lite3/set_pose', 10)
        self.get_logger().info('driving the Gazebo model /model/lite3/set_pose')

    def _send_static(self):
        """fake_lite3's static frames plus base_link -> livox_frame, in ONE message: /tf_static is
        latched with depth 1, so a second sendTransform would hide the first from late joiners."""
        sent = []
        real = self.static.sendTransform
        self.static.sendTransform = lambda t: sent.extend(t if isinstance(t, list) else [t])
        try:
            super()._send_static()
        finally:
            self.static.sendTransform = real
        lx, ly, lz, lp = MID360_MOUNT
        sent.append(self._tf('base_link', 'livox_frame', lx, ly, lz,
                             rpy_to_quat(0, math.radians(lp), 0)))
        # the colour camera (color_compress): same mount as the depth camera, as on the Gemini
        sent += [self._tf('camera_link', 'camera_color_frame', 0, 0, 0, (0.0, 0.0, 0.0, 1.0)),
                 self._tf('camera_color_frame', 'camera_color_optical_frame', 0, 0, 0,
                          rpy_to_quat(-math.pi / 2, 0, -math.pi / 2))]
        real(sent)

    def publish_cloud(self):
        """Gazebo renders the clouds (see cloud_relay)."""

    def publish_state(self, vx, vy, wz):
        super().publish_state(vx, vy, wz)
        p = Pose()
        p.position.x, p.position.y, p.position.z = float(self.x), float(self.y), float(self.z)
        (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w) = rpy_to_quat(
            self.roll, self.pitch, self.yaw)
        self.pose_pub.publish(p)


def main():
    rclpy.init()
    node = GzLite3()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
