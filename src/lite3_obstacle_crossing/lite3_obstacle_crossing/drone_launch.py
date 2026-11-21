"""drone_launch: in the final cell, turn the dog to face the drone target and launch the drone.

  ros2 run lite3_obstacle_crossing drone_launch            (robot.launch.py drone:=true starts it)
  teleop l = LAUNCH NOW (assume the dog is in the final cell), f = fire, c = cancel
  ros2 topic pub --once /drone/command std_msgs/String "{data: launch}"

When it runs
  * after the mission: /mission/state goes COMPLETE (the mission stopped in the final cell)
    and auto_after_mission is true. It waits after_mission_delay s first, so the booklet's
    "stopped in the final cell" is recorded before the dog turns (booklet v5: the dog may
    reposition after arriving, +10 for orienting to the target itself).
  * on "launch" on /drone/command: the operator teleoped the dog into the final cell and
    wants the launch now. teleop_override's l key hands control back with "abort" (so the
    mission does not walk off again) and sends "launch".

What it does
  1. LOOKING   reads /scan once: the final cell's missing wall is the open side with the
               longest clear view. Then turns, in steps, to look along: straight ahead (after
               the mission it already faces out), the open side, then 30 deg steps either side
               of it, checking the camera at each stop for the target (target_finder).
  2. AIMING    turns to the target's bearing, rechecks with the camera, and repeats until it
               is within aim_tol_deg. No target seen anywhere: aims at the open side.
  3. AIMED     stands still aim_settle s.
  4. CONFIRM   (confirm: true) waits for "fire" on /drone/command (teleop f). The booklet says
               the launch is triggered manually, so this is the default.
  5. LAUNCHED  sends the launch command to the RPi (trigger: topic / http / none) and stops.
  "cancel" (teleop c) or the operator taking over (/manual_override) stops it at any point.

State on /drone/state (latched): IDLE, LOOKING, AIMING, AIMED, CONFIRM, LAUNCHING, LAUNCHED,
CANCELLED, FAILED:<why>.

The camera image is subscribed only while aiming, so it adds no load on the NUC link during
the run (the depth cloud is what hurt FAST-LIO on 20 Nov; this is the colour image only).
"""

import json
import math
import threading
import time
import urllib.request

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import tf2_ros

from . import drone_aim
from .override import MISSION_STATE_TOPIC, OverrideListener, latched_qos
from .ros_utils import lookup_xyyaw, velocity_qos

DRONE_COMMAND_TOPIC = '/drone/command'
DRONE_STATE_TOPIC = '/drone/state'
DRONE_COMMANDS = ('launch', 'fire', 'cancel')


class Cancelled(Exception):
    pass


class DroneLaunch(Node):

    def __init__(self):
        super().__init__('drone_launch')
        P = self.declare_parameter
        P('cmd_vel_topic', '/nav_cmd_vel')
        P('cmd_vel_best_effort', False)
        P('odom_frame', 'odom')
        P('base_frame', 'base_link')
        P('scan_topic', '/scan')
        P('image_topic', '/camera/color/image_raw/compressed')
        P('camera_hfov_deg', 69.0)          # Orbbec colour, 640x480
        P('camera_yaw_deg', 0.0)            # camera heading vs the body (+ left)
        # target_finder: 'aruco' | 'colour' | 'open_side' (LiDAR only, no camera)
        P('target_finder', 'open_side')
        P('aruco_dict', 'DICT_4X4_50')
        P('aruco_ids', [-1])                # [-1] = any id
        # red, both ends of the hue circle (OpenCV H 0-179)
        P('colour_hsv', '0,120,80,10,255,255;170,120,80,179,255,255')
        P('colour_min_area', 400)
        P('open_dist', 1.5)                 # m: a beam past this is open
        P('open_min_width_deg', 20.0)
        P('search_step_deg', 30.0)
        P('search_span_deg', 180.0)
        P('look_dwell', 1.0)                # s still at each look before reading the camera
        P('aim_tol_deg', 2.0)
        P('aim_settle', 1.5)
        P('turn_speed', 0.35)               # rad/s at most
        P('turn_min_speed', 0.12)           # rad/s: slower and the dog does not turn at all
        P('turn_timeout', 15.0)
        P('auto_after_mission', True)
        P('after_mission_delay', 3.0)
        P('confirm', True)                  # wait for "fire" (teleop f) before launching
        P('confirm_timeout', 0.0)           # s, 0 = wait for ever
        # trigger: 'http' (POST JSON to trigger_url: tools/drone_rpi_listener.py on the RPi,
        # no ROS needed there), 'topic' (std_msgs/String on trigger_topic, for a ROS node on
        # the RPi) or 'none' (log only, for tests: the dog aims but nothing launches)
        P('trigger', 'http')
        P('trigger_topic', '/drone/launch')
        P('trigger_payload', 'launch')
        P('trigger_repeat', 5)              # sent this many times over a second (lossy links)
        P('trigger_url', 'http://raspberrypi.local:8080/launch')
        P('trigger_timeout', 2.0)
        self.p = {n: self.get_parameter(n).value for n in (
            'cmd_vel_topic', 'cmd_vel_best_effort', 'odom_frame', 'base_frame', 'scan_topic',
            'image_topic', 'camera_hfov_deg', 'camera_yaw_deg', 'target_finder', 'aruco_dict',
            'aruco_ids', 'colour_hsv', 'colour_min_area', 'open_dist', 'open_min_width_deg',
            'search_step_deg', 'search_span_deg', 'look_dwell', 'aim_tol_deg', 'aim_settle',
            'turn_speed', 'turn_min_speed', 'turn_timeout', 'auto_after_mission',
            'after_mission_delay', 'confirm', 'confirm_timeout', 'trigger', 'trigger_topic',
            'trigger_payload', 'trigger_repeat', 'trigger_url', 'trigger_timeout')}
        self.cb = ReentrantCallbackGroup()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, self.p['cmd_vel_topic'],
                                             velocity_qos(self.p['cmd_vel_best_effort']))
        self.state_pub = self.create_publisher(String, DRONE_STATE_TOPIC, latched_qos())
        self.trigger_pub = self.create_publisher(String, self.p['trigger_topic'], 10)
        self.override = OverrideListener(self, self.cb)
        self.scan = None
        self.image = None               # (monotonic time, msg)
        self.image_sub = None
        self.create_subscription(LaserScan, self.p['scan_topic'],
                                 lambda m: setattr(self, 'scan', (time.monotonic(), m)),
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
                                 callback_group=self.cb)
        self.create_subscription(String, DRONE_COMMAND_TOPIC, self.on_command, 10,
                                 callback_group=self.cb)
        self.mission_state = None
        self.create_subscription(String, MISSION_STATE_TOPIC, self.on_mission_state,
                                 latched_qos(), callback_group=self.cb)
        self.commands = []              # (monotonic, command)
        self.busy = threading.Lock()
        self.after_mission_seen = False
        self.set_state('IDLE')

    # ---------------------------------------------------------------- plumbing
    def log(self, s):
        self.get_logger().info(s)

    def set_state(self, s):
        self.state = s
        self.state_pub.publish(String(data=s))
        self.log(f'drone: {s}')

    def on_command(self, m):
        c = m.data.strip().lower()
        if c not in DRONE_COMMANDS:
            self.get_logger().warn(f'unknown drone command "{m.data}"')
            return
        self.commands.append((time.monotonic(), c))
        if c == 'launch':
            self.start('operator says launch now', from_mission=False)

    def on_mission_state(self, m):
        prev, self.mission_state = self.mission_state, m.data
        if m.data == 'COMPLETE' and prev != 'COMPLETE' and self.p['auto_after_mission'] \
                and not self.after_mission_seen:
            self.after_mission_seen = True
            self.start('mission complete in the final cell', from_mission=True)

    def command_since(self, t, *wanted):
        for when, c in reversed(self.commands):
            if when >= t and (not wanted or c in wanted):
                return c
        return None

    def start(self, why, from_mission):
        if not self.busy.acquire(blocking=False):
            self.log(f'drone: already running ({self.state}), ignoring "{why}"')
            return
        threading.Thread(target=self._sequence, args=(why, from_mission), daemon=True).start()

    def check(self, t0):
        """Raise Cancelled on "cancel" or when the operator takes over."""
        if self.command_since(t0, 'cancel'):
            raise Cancelled('cancelled by the operator')
        if self.override.engaged:
            raise Cancelled('the operator took over')

    def stop(self):
        self.cmd_pub.publish(Twist())

    def still(self, seconds, t0):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.check(t0)
            self.stop()
            time.sleep(0.1)

    def yaw(self):
        p = lookup_xyyaw(self.tf_buffer, self.p['odom_frame'], self.p['base_frame'])
        return None if p is None else p[2]

    # ---------------------------------------------------------------- moving
    def turn_to(self, target_yaw, t0):
        """Turn on the spot to odom yaw target_yaw. Returns the yaw error left (rad)."""
        tol = math.radians(self.p['aim_tol_deg'])
        end = time.monotonic() + self.p['turn_timeout']
        err = 0.0
        while time.monotonic() < end:
            self.check(t0)
            y = self.yaw()
            if y is None:
                raise RuntimeError(f'no TF {self.p["odom_frame"]} -> {self.p["base_frame"]}')
            err = drone_aim.wrap(target_yaw - y)
            if abs(err) <= tol:
                break
            w = max(self.p['turn_min_speed'], min(self.p['turn_speed'], 1.2 * abs(err)))
            t = Twist()
            t.angular.z = math.copysign(w, err)
            self.cmd_pub.publish(t)
            time.sleep(0.05)
        self.stop()
        return err

    # ---------------------------------------------------------------- seeing
    def open_side(self):
        """Bearing (rad, + left) of the final cell's missing wall from the latest scan."""
        s = self.scan
        if s is None or time.monotonic() - s[0] > 2.0:
            return None
        m = s[1]
        r = drone_aim.open_bearing(m.ranges, m.angle_min, m.angle_increment,
                                   self.p['open_dist'], self.p['open_min_width_deg'])
        if r is None:
            return None
        b, width, mean = r
        self.log(f'drone: open side at {math.degrees(b):+.0f} deg, '
                 f'{math.degrees(width):.0f} deg wide, clear {mean:.1f} m')
        return b

    def want_images(self, on):
        if on and self.image_sub is None and self.p['target_finder'] in ('aruco', 'colour'):
            from sensor_msgs.msg import CompressedImage, Image
            topic = self.p['image_topic']
            self.image = None
            self.image_sub = self.create_subscription(
                CompressedImage if topic.endswith('compressed') else Image, topic,
                lambda m: setattr(self, 'image', (time.monotonic(), m)),
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
                callback_group=self.cb)
        elif not on and self.image_sub is not None:
            self.destroy_subscription(self.image_sub)
            self.image_sub = None

    def bgr(self, msg):
        import cv2
        if hasattr(msg, 'format'):          # CompressedImage
            return cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        img = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width, -1)
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img

    def target_bearing(self, after):
        """Bearing (rad, + left, body frame) of the target in a camera image newer than
        `after`, or None (not seen, no camera, or finder 'open_side')."""
        finder = self.p['target_finder']
        if finder not in ('aruco', 'colour'):
            return None
        end = time.monotonic() + 1.5
        while time.monotonic() < end and (self.image is None or self.image[0] < after):
            time.sleep(0.05)
        if self.image is None or self.image[0] < after:
            self.get_logger().warn('drone: no fresh camera image', throttle_duration_sec=5.0)
            return None
        try:
            img = self.bgr(self.image[1])
            if img is None:
                return None
            if finder == 'aruco':
                ids = tuple(i for i in self.p['aruco_ids'] if i >= 0)
                hit = drone_aim.find_aruco(img, self.p['aruco_dict'], ids)
            else:
                hit = drone_aim.find_colour(img, drone_aim.parse_hsv_ranges(self.p['colour_hsv']),
                                            self.p['colour_min_area'])
        except Exception as e:          # noqa: BLE001 - a bad frame or no cv2: aim by LiDAR
            self.get_logger().error(f'drone: target finder failed: {e!r}')
            return None
        if hit is None:
            return None
        b = drone_aim.pixel_bearing(hit[0], img.shape[1], self.p['camera_hfov_deg']) + \
            math.radians(self.p['camera_yaw_deg'])
        self.log(f'drone: target seen at {math.degrees(b):+.1f} deg ({finder}, px {hit[0]:.0f})')
        return b

    # ---------------------------------------------------------------- the sequence
    def _sequence(self, why, from_mission):
        t0 = time.monotonic()
        try:
            self.log(f'drone: starting ({why})')
            if from_mission:
                self.still(self.p['after_mission_delay'], t0)
            self.want_images(True)
            self.set_state('LOOKING')
            self.still(0.5, t0)
            y0 = self.yaw()
            if y0 is None:
                raise RuntimeError(f'no TF {self.p["odom_frame"]} -> {self.p["base_frame"]}')
            opened = self.open_side()
            first = ([0.0] if from_mission else []) + ([opened] if opened is not None else [])
            target = None                   # odom yaw of the target
            for rel in drone_aim.search_yaws(first, self.p['search_step_deg'],
                                             self.p['search_span_deg']):
                self.turn_to(y0 + rel, t0)
                self.still(self.p['look_dwell'], t0)
                b = self.target_bearing(time.monotonic() - 0.3)
                if b is not None:
                    target = (self.yaw() or y0 + rel) + b
                    break
                if self.p['target_finder'] not in ('aruco', 'colour'):
                    break                   # nothing to look for: aim at the open side
            self.set_state('AIMING')
            if target is None:
                if opened is None:
                    raise RuntimeError('no target seen and no open side in the scan')
                self.get_logger().warn('drone: target not seen, aiming at the open side')
                target = y0 + opened
                self.turn_to(target, t0)
            else:
                for _ in range(3):
                    self.turn_to(target, t0)
                    self.still(self.p['look_dwell'], t0)
                    b = self.target_bearing(time.monotonic() - 0.3)
                    if b is None:
                        break
                    target = (self.yaw() or target) + b
                    if abs(b) <= math.radians(self.p['aim_tol_deg']):
                        break
            self.want_images(False)
            self.set_state('AIMED')
            self.still(self.p['aim_settle'], t0)
            if self.p['confirm']:
                self.set_state('CONFIRM')
                self.get_logger().warn('drone: AIMED. teleop f = fire, c = cancel (or: ros2 '
                                       f'topic pub --once {DRONE_COMMAND_TOPIC} '
                                       'std_msgs/String "{data: fire}")')
                asked = time.monotonic()
                while self.command_since(asked, 'fire') is None:
                    self.check(t0)
                    self.stop()
                    if self.p['confirm_timeout'] and \
                            time.monotonic() - asked > self.p['confirm_timeout']:
                        raise Cancelled('no fire command in time')
                    time.sleep(0.1)
            self.set_state('LAUNCHING')
            self.stop()
            self.send_trigger()
            self.set_state('LAUNCHED')
        except Cancelled as e:
            self.stop()
            self.set_state('CANCELLED')
            self.log(f'drone: {e}')
        except Exception as e:          # noqa: BLE001
            self.stop()
            self.set_state(f'FAILED:{e}')
        finally:
            self.want_images(False)
            self.busy.release()

    def send_trigger(self):
        mode = self.p['trigger']
        if mode == 'topic':
            for _ in range(max(1, int(self.p['trigger_repeat']))):
                self.trigger_pub.publish(String(data=self.p['trigger_payload']))
                time.sleep(0.2)
            self.log(f'drone: sent "{self.p["trigger_payload"]}" on {self.p["trigger_topic"]}')
        elif mode == 'http':
            body = json.dumps({'command': self.p['trigger_payload']}).encode()
            req = urllib.request.Request(self.p['trigger_url'], data=body, method='POST',
                                         headers={'Content-Type': 'application/json'})
            with urllib.request.urlopen(req, timeout=self.p['trigger_timeout']) as r:
                self.log(f'drone: POST {self.p["trigger_url"]} -> {r.status}')
        else:
            self.get_logger().warn('drone: trigger none: NOT launching (test mode)')


def main():
    rclpy.init()
    node = DroneLaunch()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
