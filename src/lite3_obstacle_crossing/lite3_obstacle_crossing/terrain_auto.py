#!/usr/bin/env python3
"""terrain_auto: identify the terrain cell ahead, then run the matching custom_code crossing.

Group 14 test node. Standalone: does not touch the mission, the detector or the manager.

  mode:=classify   (default) only looks: logs the Voter's verdict about once a second.
  mode:=run        after a stable verdict, drives (pre-approach on flat, then custom_terrain).
                   With dry_run:=true (default) the whole drive is played on a simulated dog and
                   nothing is sent to the robot. Moving the real dog needs BOTH dry_run:=false
                   and confirm_run:=true.

Start lite3_auto first, stand the dog square to the cell 1.1-1.6 m from its edge with FAST-LIO
started on a flat floor, a spotter next to it and the remote in hand. Use the remote to take over
at any time: /manual_override True (teleop_override) stops the run at once.

Needs the depth image: the real-dog launch has camera:=false by default (the depth stream
saturates the link), so start the camera yourself and expect FAST-LIO to suffer.

  ros2 run lite3_obstacle_crossing terrain_auto --ros-args -p mode:=run -p dry_run:=false \
      -p confirm_run:=true
(the entry point exists once setup_with_terrain_test.py is used; otherwise
 python3 -m lite3_obstacle_crossing.terrain_auto)
"""
import math
import threading
import time

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import Twist
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool
from transfer_interfaces.msg import MotionSimpleCMD

from . import auto_run as ar
from . import custom_code
from . import lite3_commands as cmds
from . import terrain_classifier as tc
from .override import OVERRIDE_TOPIC, latched_qos
from .ros_utils import lookup_xyyaw, lookup_z_tilt, simple_cmd_qos, velocity_qos


class RosDog:
    def __init__(self, node, tfbuf, cmd_pub, simple_pub, robot_frame, global_frame):
        self.node, self.tf, self.cmd_pub, self.simple_pub = node, tfbuf, cmd_pub, simple_pub
        self.robot, self.world = robot_frame, global_frame
        self.override = False

    def pose(self):
        return lookup_xyyaw(self.tf, self.world, self.robot)

    def tilt(self):
        r = lookup_z_tilt(self.tf, self.world, self.robot)
        return None if r is None else (0.0, r[1])

    def send_vel(self, vx, vy, wz):
        m = Twist()
        m.linear.x, m.linear.y, m.angular.z = float(vx), float(vy), float(wz)
        self.cmd_pub.publish(m)

    def set_gait(self, name):
        self.simple_pub.publish(cmds.simple_cmd(MotionSimpleCMD, cmds.GAITS[name]))

    def sleep(self, s):
        time.sleep(s)

    def now(self):
        return time.monotonic()

    def cancelled(self):
        return self.override or not rclpy.ok()


class TerrainAuto(Node):
    def __init__(self):
        super().__init__('terrain_auto')
        P = self.declare_parameter
        P('depth_topic', '/camera/depth/image_raw')
        P('info_topic', '/camera/depth/camera_info')
        P('global_frame', 'odom')
        P('robot_frame', 'base_link')
        P('cmd_vel_topic', '/nav_cmd_vel')
        P('mode', 'classify')
        P('dry_run', True)
        P('confirm_run', False)
        P('stride', 2)
        P('rate_hz', 5.0)
        P('max_skew_deg', 10.0)
        P('edge_min', 0.6)
        P('edge_max', 1.8)
        P('standoff', 0.45)
        g = self.get_parameter
        self.mode = g('mode').value
        self.dry = bool(g('dry_run').value)
        self.confirm = bool(g('confirm_run').value)
        self.stride = int(g('stride').value)
        self.world, self.robot = g('global_frame').value, g('robot_frame').value
        self.params = tc.ClassifierParams()
        self.voter = tc.Voter()
        self.K = None
        self.busy = False
        self.done = False
        self.last_log = 0.0
        self.last_proc = 0.0
        self.stale = 0

        self.tfbuf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tfbuf, self)
        self.cmd_pub = self.create_publisher(Twist, g('cmd_vel_topic').value, velocity_qos(False))
        self.simple_pub = self.create_publisher(MotionSimpleCMD, '/simple_cmd', simple_cmd_qos())
        self.dog = RosDog(self, self.tfbuf, self.cmd_pub, self.simple_pub, self.robot, self.world)
        self.create_subscription(CameraInfo, g('info_topic').value, self.on_info, 1)
        self.create_subscription(Image, g('depth_topic').value, self.on_depth,
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, OVERRIDE_TOPIC, self.on_override, latched_qos())
        self.get_logger().info(
            f'terrain_auto: mode={self.mode} dry_run={self.dry} confirm_run={self.confirm}; '
            f'waiting for {g("depth_topic").value}')

    def on_override(self, msg):
        self.dog.override = bool(msg.data)

    def on_info(self, msg):
        self.K = list(msg.k)

    def on_depth(self, msg):
        now = time.monotonic()
        if self.K is None or self.busy or self.done or \
                now - self.last_proc < 1.0 / self.get_parameter('rate_hz').value:
            return
        self.last_proc = now
        if msg.encoding not in ('16UC1', 'mono16'):
            self.get_logger().warn(f'depth encoding {msg.encoding} not handled (need 16UC1, mm)',
                                   throttle_duration_sec=10.0)
            return
        img = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width)
        if self.stride > 1:
            img = img[::self.stride, ::self.stride]
        pts = tc.depth_to_points(img, self.K, self.stride)
        if len(pts) == 0:
            return
        stamp = rclpy.time.Time.from_msg(msg.header.stamp)
        from rclpy.duration import Duration
        from rclpy.time import Time
        # FAST-LIO's pose can lag the image by ~0.5 s: wait a moment for it, else use the latest
        # pose (fine while the dog stands still; a moving dog is not judged on it)
        when = stamp
        try:
            if not self.tfbuf.can_transform(self.world, msg.header.frame_id, stamp,
                                            Duration(seconds=0.3)):
                when = Time()
                self.stale += 1
            Tc = self.tfbuf.lookup_transform(self.world, msg.header.frame_id, when)
            Rb = lookup_xyyaw(self.tfbuf, self.world, self.robot, when)
        except Exception as e:
            self.get_logger().warn(f'no TF: {e}', throttle_duration_sec=5.0)
            return
        if Rb is None:
            return
        world = custom_transform(pts, Tc)
        u, v = tc.to_robot_frame(world, (Rb[0], Rb[1]), Rb[2])
        fz = tc.floor_height(u, v, world[:, 2], self.params)
        if not math.isfinite(fz):
            self.get_logger().warn('no floor in view', throttle_duration_sec=5.0)
            return
        guess = tc.classify_points(u, v, world[:, 2] - fz, self.params)
        self.voter.add(guess)
        dec = self.voter.decision()
        if now - self.last_log > 1.0:
            self.last_log = now
            self.get_logger().info(
                f'guess={guess.kind} ({guess.score:.2f}) edge={guess.features.get("edge_dist")} '
                f'vote={dec["kind"] if dec else "none yet"} | '
                + ' '.join(f'{k}={guess.features.get(k)}' for k in
                           ('rough_share', 'ramp_share', 'level_share', 'dips',
                            'lateral_spread', 'entry_step', 'top_spread', 'coverage'))
                + f' | scores={ {k: round(v, 2) for k, v in guess.scores.items()} }')
        if self.mode == 'run' and dec and not self.busy:
            self.maybe_run(dec)

    def maybe_run(self, dec):
        log = self.get_logger()
        g = self.get_parameter
        edge, skew = dec['edge_dist'], dec['edge_skew_deg']
        if edge is None or not (g('edge_min').value <= edge <= g('edge_max').value):
            log.info(f'{dec["kind"]} seen but edge at {edge} m is outside '
                     f'{g("edge_min").value}-{g("edge_max").value} m: not starting',
                     throttle_duration_sec=5.0)
            return
        if skew is not None and abs(skew) > g('max_skew_deg').value:
            log.warn(f'dog is {skew} deg off square to the edge (limit {g("max_skew_deg").value}): '
                     f'turn it square and start again', throttle_duration_sec=5.0)
            return
        if not self.dry and not self.confirm:
            log.warn('would run, but dry_run is false and confirm_run is not set: not moving',
                     throttle_duration_sec=5.0)
            return
        self.busy = True
        threading.Thread(target=self.run_crossing, args=(dec,), daemon=True).start()

    def run_crossing(self, dec):
        log = self.get_logger()
        kind = dec['kind']
        typ = ar.KIND_TO_TYPE[kind]
        try:
            if self.dry:
                dog = ar.SimDog(echo=log.info)
                log.info('DRY RUN on a simulated dog: nothing is sent to the robot')
            else:
                dog = self.dog
                if not cmds.wait_for_subscriber(self.simple_pub, 5.0, log, self):
                    raise ar.Aborted('robot driver is not subscribed to /simple_cmd')
            standoff = self.get_parameter('standoff').value
            edge = dec['edge_dist']
            # a single step is climbed after a pause 20-30 cm before it
            standoff = min(standoff, edge) if kind != 'step' else edge
            plan = ar.build_plan(typ, standoff, ar.DEFAULTS)
            run = ar.AutoRun(dog, typ, plan, log=log, step_height=dec.get('entry_step') or 0.0)
            log.info(f'{kind} at {edge:.2f} m: {typ}, pre-approach {max(edge - standoff, 0):.2f} m')
            run.gait(ar.DEFAULTS['flat_gait'])
            lead = edge - standoff
            if lead > 0.03:
                run.walk(lead, ar.DEFAULTS['approach_speed'], state='APPROACH')
            run.stop(1.0)
            custom_code.custom_terrain(run)
            run.gait(ar.DEFAULTS['flat_gait'])
            log.info('crossing done; stopped. Taking it from here is up to the person.')
        except ar.Retryable as e:
            log.error(f'crossing stopped ({e}). NOT backing out automatically: use the remote.')
        except ar.Aborted as e:
            log.error(f'aborted: {e}')
        except Exception as e:
            log.error(f'crashed: {e!r}')
        finally:
            if not self.dry:
                self.dog.send_vel(0.0, 0.0, 0.0)
            self.done = True       # one go per start; restart the node for another
            self.busy = False


def custom_transform(pts, tf):
    from .ros_utils import transform_points
    return transform_points(pts, tf)


def main(args=None):
    rclpy.init(args=args)
    node = TerrainAuto()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.dog.send_vel(0.0, 0.0, 0.0)
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
