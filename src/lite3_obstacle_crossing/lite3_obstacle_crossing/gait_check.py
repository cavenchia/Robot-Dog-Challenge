"""gait_check: first-session test of one gait code on flat ground, in open space.

  ros2 run lite3_obstacle_crossing gait_check --ros-args -p gait:=rug_h_step

Sends the gait from obstacles.yaml, waits, walks forward `distance` at `speed`, stops,
switches back to the flat gait. Watch the dog's lights (white flashing twice = gait change)
and keep a hand on the remote. Ctrl-C stops it at any point.
"""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
import tf2_ros

from transfer_interfaces.msg import MotionSimpleCMD

from . import lite3_commands as cmds
from .obstacle_types import load_config
from .ros_utils import lookup_xyyaw, velocity_qos, simple_cmd_qos


def main():
    rclpy.init()
    node = Node('gait_check')
    node.declare_parameter('config_file', '')
    node.declare_parameter('gait', 'rug_general')
    node.declare_parameter('distance', 0.3)
    node.declare_parameter('speed', 0.1)
    node.declare_parameter('odom_frame', 'odom')
    node.declare_parameter('robot_frame', 'base_link')
    node.declare_parameter('cmd_vel_topic', '/cmd_vel')
    gp = lambda n: node.get_parameter(n).value  # noqa: E731
    cfg_path = gp('config_file')
    if not cfg_path:
        from ament_index_python.packages import get_package_share_directory
        import os
        cfg_path = os.path.join(get_package_share_directory('lite3_obstacle_crossing'),
                                'config', 'obstacles.yaml')
    cfg = load_config(cfg_path)
    gait = gp('gait')
    if gait not in cfg.gaits:
        raise SystemExit(f'unknown gait {gait}; known: {list(cfg.gaits)}')
    cmd = node.create_publisher(Twist, gp('cmd_vel_topic'), velocity_qos(False))
    simple = node.create_publisher(MotionSimpleCMD, '/simple_cmd', simple_cmd_qos())
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)
    log = node.get_logger()

    def spin_for(seconds, twist=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            cmd.publish(twist or Twist())
            rclpy.spin_once(node, timeout_sec=0.05)

    try:
        spin_for(1.0)
        if not cmds.wait_for_subscriber(simple, 5.0, log):
            raise SystemExit(1)
        log.info(f'switching to {gait} ({hex(cfg.gaits[gait])})')
        simple.publish(cmds.simple_cmd(MotionSimpleCMD, cfg.gaits[gait]))
        spin_for(2.0)
        start = lookup_xyyaw(buf, gp('odom_frame'), gp('robot_frame'))
        if start is None:
            log.warn('no odometry TF, walking on time only')
        t = Twist()
        t.linear.x = float(gp('speed'))
        t_end = time.monotonic() + gp('distance') / gp('speed') * 2 + 3
        while time.monotonic() < t_end:
            cur = lookup_xyyaw(buf, gp('odom_frame'), gp('robot_frame'))
            if start and cur and math.hypot(cur[0] - start[0], cur[1] - start[1]) >= gp('distance'):
                break
            if not start and time.monotonic() > t_end - 3 - gp('distance') / gp('speed'):
                break
            spin_for(0.05, t)
        spin_for(1.0)
        log.info(f'back to {cfg.flat_gait}')
        simple.publish(cmds.simple_cmd(MotionSimpleCMD, cfg.gaits[cfg.flat_gait]))
        spin_for(2.0)
        log.info('done')
    except KeyboardInterrupt:
        pass
    finally:
        try:
            cmd.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()
