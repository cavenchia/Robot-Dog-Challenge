"""drone_launch: in the final cell, turn the dog to face the drone target and launch the drone.

  ros2 run lite3_obstacle_crossing drone_launch            (robot.launch.py drone:=true starts it)
  teleop l = LAUNCH NOW (assume the dog is in the final cell), f = fire by hand, c = cancel
  ros2 topic pub --once /drone/command std_msgs/String "{data: launch}"

The target: a lit ball ~1.5 m across, bottom 2 m up, ~15 m from the launch box. Guide, wiring
and parameters: docs/DRONE_LAUNCH.md.

When it runs
  * after the mission: /mission/state goes COMPLETE (stopped in the final cell) and
    auto_after_mission is true. It waits after_mission_delay s first, so the stop counts.
  * on "launch" on /drone/command (teleop l, which first ends the mission with "abort").
  * "fire" (teleop f) launches at once whatever it is doing; an aim in progress stops.

Steps: LOOKING (open side from /scan as a hint, then the ball by camera colour and/or LiDAR),
AIMING (turn to it, recheck, within aim_tol_deg; not seen: the open side), AIMED (stand still),
CONFIRM (only with confirm: true, waits for fire), LAUNCHING, LAUNCHED. "cancel" or the operator
taking over stops it. State on /drone/state (latched).
"""

import json
import math
import threading
import time
import urllib.error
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


class FiredByHand(Exception):
    """The operator pressed fire mid-aim: fire_now launches, the aim just stops."""


class DroneLaunch(Node):

    def __init__(self):
        super().__init__('drone_launch')
        self.cb = ReentrantCallbackGroup()
        P = self.declare_parameter
        P('cmd_vel_topic', '/nav_cmd_vel')
        P('cmd_vel_best_effort', False)
        P('odom_frame', 'odom')
        P('base_frame', 'base_link')
        P('scan_topic', '/scan')
        P('image_topic', '/lite3_nav/relay/colour/compressed')   # '' = no camera (LiDAR only)
        P('camera_hfov_deg', 69.0)          # Orbbec colour, 640x480
        P('camera_yaw_deg', 0.0)            # camera heading vs the body (+ left)
        # target_finder: 'auto' (default: the lit ball by colour in image_topic when it is in
        # view, else the hanging ball in the Mid-360 cloud), 'colour', 'lidar', 'aruco', or
        # 'open_side' (aim through the final cell's missing wall, nothing else).
        # image_topic: the dog's own front camera (level, low res), NOT the Orbbec, which
        # looks 20 deg down and can't see a ball 2-3.5 m up at 15 m
        P('target_finder', 'auto')
        # the colour stream comes through cloud_relay (navigation.launch colour_topic:=...),
        # which pulls it from the camera only while this node asks on colour_request_topic
        P('colour_request_topic', '/lite3_nav/colour_request')
        P('cloud_topic', '/lite3_nav/relay/livox')   # cloud_relay's copy of /livox/points
        P('level_frame', 'base_flat')       # level frame on the dog (flat_base)
        P('floor_z', -0.365)                # floor height in level_frame
        P('ball_bottom', 1.25)              # m above the floor: centre 2 m (caven 2026-11-24)
        P('ball_diameter', 1.5)
        P('ball_range', 15.0)               # m, roughly, from the launch box
        P('ball_max_range', 30.0)
        P('cloud_window', 0.8)              # s of LiDAR clouds pooled per look (< look_dwell)
        P('aruco_dict', 'DICT_4X4_50')
        P('aruco_ids', [-1])                # [-1] = any id
        # red, both ends of the hue circle (OpenCV H 0-179)
        P('colour_hsv', 'glow')             # 'glow' = lit ball in any colour, or HSV ranges
        P('colour_above_middle', True)      # the ball must be in the top half of the image
        P('colour_min_area', 60)            # px: the ball is ~20 px across at 320x240
        P('open_dist', 1.5)                 # m: a beam past this is open
        P('open_min_width_deg', 20.0)
        P('search_step_deg', 30.0)
        P('search_span_deg', 180.0)
        P('look_dwell', 1.0)                # s still at each look before reading the camera
        P('camera_wait', 1.5)               # s to wait for a fresh image after a look
        P('debug_dir', '')                  # save each looked-at image here ('' = no)
        P('aim_tol_deg', 1.0)             # 1 deg = 0.26 m at 15 m (ball radius 0.75)
        P('aim_settle', 1.5)
        P('turn_speed', 0.35)               # rad/s at most
        P('turn_min_speed', 0.12)           # rad/s: slower and the dog does not turn at all
        P('turn_timeout', 15.0)
        # after the mission's stop: one short slow straight step towards the open side, so the
        # final cell's side walls are not in the drone's way (caven 2026-11-26). Only when the
        # open side is within step_max_off_deg of the heading; stops at once if /scan shows
        # anything within step_clear m ahead. 0 turns it off
        P('step_forward', 0.25)             # m
        P('step_speed', 0.10)               # m/s
        P('step_clear', 0.60)               # m from the LiDAR, cone +-25 deg ahead
        P('step_max_off_deg', 30.0)
        P('auto_after_mission', True)
        P('after_mission_delay', 3.0)
        P('confirm', False)                 # true: wait for "fire" (teleop f) before launching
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
        # shared secret the RPi listener checks (its --token). Keep it out of the repo: put it
        # in a file on the VC and pass the path here, or the token itself
        P('trigger_token', '')
        P('trigger_token_file', '')
        self.p = {n: self.get_parameter(n).value for n in (
            'cmd_vel_topic', 'cmd_vel_best_effort', 'odom_frame', 'base_frame', 'scan_topic',
            'image_topic', 'camera_hfov_deg', 'camera_yaw_deg', 'target_finder', 'aruco_dict',
            'aruco_ids', 'colour_hsv', 'colour_min_area', 'open_dist', 'open_min_width_deg',
            'search_step_deg', 'search_span_deg', 'look_dwell', 'aim_tol_deg', 'aim_settle',
            'turn_speed', 'turn_min_speed', 'turn_timeout', 'auto_after_mission',
            'step_forward', 'step_speed', 'step_clear', 'step_max_off_deg',
            'after_mission_delay', 'confirm', 'confirm_timeout', 'trigger', 'trigger_topic',
            'trigger_payload', 'trigger_repeat', 'trigger_url', 'trigger_timeout',
            'trigger_token', 'trigger_token_file', 'cloud_topic', 'level_frame', 'floor_z',
            'ball_bottom', 'ball_diameter', 'ball_range', 'ball_max_range', 'cloud_window',
            'colour_above_middle', 'colour_request_topic', 'camera_wait', 'debug_dir')}
        self.n_saved = 0
        from std_msgs.msg import Float32
        self.colour_req_pub = self.create_publisher(Float32, self.p['colour_request_topic'], 10)
        self.create_timer(1.0, self.ask_colour, callback_group=self.cb)
        if self.p['trigger_token_file'] and not self.p['trigger_token']:
            try:
                with open(self.p['trigger_token_file']) as f:
                    self.p['trigger_token'] = f.read().strip()
            except OSError as e:
                self.get_logger().error(f'drone: cannot read trigger_token_file: {e}')
        self.clouds = []                # (monotonic, Nx3 in level_frame)
        self.cloud_sub = None
        self.fire_lock = threading.Lock()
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
        elif c == 'fire' and self.state != 'CONFIRM':
            # a manual launch, whatever the dog is doing: an aim still running is cancelled
            # (its loop sees the "fire" as a stop) and the launch goes now
            threading.Thread(target=self.fire_now, args=('operator pressed fire',),
                             daemon=True).start()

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

    def check(self, t0, fire_ok=False):
        """Raise Cancelled on "cancel", on a manual "fire" (fire_now launches) or when the
        operator takes over."""
        if self.command_since(t0, 'cancel'):
            raise Cancelled('cancelled by the operator')
        if not fire_ok and self.command_since(t0, 'fire'):
            raise FiredByHand()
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

    def yaw_or(self, default):
        y = self.yaw()
        return default if y is None else y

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

    def ahead_clear(self):
        """Nearest /scan return within +-25 deg of straight ahead (m), or None (no scan)."""
        s = self.scan
        if s is None or time.monotonic() - s[0] > 1.0:
            return None
        m = s[1]
        best = float('inf')
        for k, r in enumerate(m.ranges):
            a = drone_aim.wrap(m.angle_min + k * m.angle_increment)
            if abs(a) <= math.radians(25.0) and math.isfinite(r) and r > m.range_min:
                best = min(best, r)
        return best

    def step_out(self, opened, t0):
        """One short slow straight step towards the open side (caven 2026-11-26)."""
        d = float(self.p['step_forward'])
        if d <= 0.0 or opened is None or \
                abs(opened) > math.radians(self.p['step_max_off_deg']):
            return
        y = self.yaw()
        if y is None:
            return
        self.turn_to(y + opened, t0)
        p0 = lookup_xyyaw(self.tf_buffer, self.p['odom_frame'], self.p['base_frame'])
        if p0 is None:
            return
        self.set_state('STEPPING')
        end = time.monotonic() + d / max(self.p['step_speed'], 0.05) + 3.0
        gone = 0.0
        while time.monotonic() < end:
            self.check(t0)
            free = self.ahead_clear()
            if free is None or free < self.p['step_clear']:
                self.log(f'drone: step out stopped at {gone:.2f} m (clear '
                         f'{"no scan" if free is None else f"{free:.2f} m"})')
                break
            p = lookup_xyyaw(self.tf_buffer, self.p['odom_frame'], self.p['base_frame'])
            if p is None:
                break
            gone = math.hypot(p[0] - p0[0], p[1] - p0[1])
            if gone >= d:
                break
            t = Twist()
            t.linear.x = float(self.p['step_speed'])
            self.cmd_pub.publish(t)
            time.sleep(0.05)
        self.stop()
        self.log(f'drone: stepped {gone:.2f} m towards the open side')
        self.still(1.0, t0)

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

    def ask_colour(self):
        """While aiming, keep the relay's colour pull alive (2 s at a time)."""
        if self.image_sub is not None:
            from std_msgs.msg import Float32
            self.colour_req_pub.publish(Float32(data=2.0))

    def on_cloud(self, m):
        from .ros_utils import cloud_to_xyz, transform_points
        try:
            tf = self.tf_buffer.lookup_transform(self.p['level_frame'], m.header.frame_id,
                                                 rclpy.time.Time())
            pts = transform_points(cloud_to_xyz(m, max_points=40000), tf)
        except Exception as e:          # noqa: BLE001
            self.get_logger().warn(f'drone: cloud skipped: {e!r}', throttle_duration_sec=5.0)
            return
        now = time.monotonic()
        self.clouds = [c for c in self.clouds if now - c[0] < 3.0] + [(now, pts)]

    def want_images(self, on):
        if on and self.cloud_sub is None and self.p['target_finder'] in ('lidar', 'auto'):
            from sensor_msgs.msg import PointCloud2
            self.clouds = []
            self.cloud_sub = self.create_subscription(
                PointCloud2, self.p['cloud_topic'], self.on_cloud,
                QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT),
                callback_group=self.cb)
        elif not on and self.cloud_sub is not None:
            self.destroy_subscription(self.cloud_sub)
            self.cloud_sub = None
            self.clouds = []
        if on and self.image_sub is None and self.p['image_topic'] and \
                self.p['target_finder'] in ('aruco', 'colour', 'auto', 'ball'):
            from sensor_msgs.msg import CompressedImage, Image
            topic = self.p['image_topic']
            self.image = None
            self.image_sub = True       # ask_colour runs from now
            self.ask_colour()
            self.image_sub = self.create_subscription(
                CompressedImage if topic.endswith(('compressed', '/scene/frame')) else Image,
                topic,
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

    def lidar_bearing(self, after, hint=None):
        """Bearing (rad, + left of the body) of the ball in the clouds pooled since `after`."""
        end = time.monotonic() + self.p['cloud_window'] + 1.0
        while time.monotonic() < end and \
                sum(1 for c in self.clouds if c[0] >= after) < 3:
            time.sleep(0.05)
        got = [c[1] for c in self.clouds if c[0] >= after]
        if not got:
            self.get_logger().warn('drone: no LiDAR clouds on ' + self.p['cloud_topic'],
                                   throttle_duration_sec=5.0)
            return None
        hit = drone_aim.find_ball(
            np.vstack(got), floor_z=self.p['floor_z'], bottom=self.p['ball_bottom'],
            diameter=self.p['ball_diameter'], expect_range=self.p['ball_range'],
            max_range=self.p['ball_max_range'], hint=hint)
        if hit is None:
            return None
        b, rng, height, n = hit
        # the level frame turns with the body's yaw, so this is a bearing off the heading
        self.log(f'drone: ball seen at {math.degrees(b):+.1f} deg, {rng:.1f} m, centre '
                 f'{height:.1f} m up ({n} returns)')
        return b

    def target_bearing(self, after, hint=None):
        """Bearing (rad, + left, body frame) of the target seen after `after`, or None (not
        seen, no sensor data, or finder 'open_side')."""
        finder = self.p['target_finder']
        if finder == 'auto':
            b = self.camera_bearing(after, 'ball', wait=self.p['camera_wait']) \
                if self.p['image_topic'] \
                else None
            return b if b is not None else \
                self.lidar_bearing(after - self.p['cloud_window'] + 0.3, hint)
        if finder == 'lidar':
            return self.lidar_bearing(after - self.p['cloud_window'] + 0.3, hint)
        if finder not in ('aruco', 'colour', 'ball'):
            return None
        return self.camera_bearing(after, finder, wait=self.p['camera_wait'])

    def camera_bearing(self, after, finder, wait=1.5):
        end = time.monotonic() + wait
        while time.monotonic() < end and (self.image is None or self.image[0] < after):
            time.sleep(0.05)
        if self.image is None or self.image[0] < after:
            self.get_logger().warn('drone: no fresh camera image', throttle_duration_sec=5.0)
            return None
        try:
            img = self.bgr(self.image[1])
            if img is None:
                return None
            if self.p['debug_dir']:
                import cv2
                import os
                os.makedirs(self.p['debug_dir'], exist_ok=True)
                self.n_saved += 1
                cv2.imwrite(os.path.join(self.p['debug_dir'],
                                         f'look_{self.n_saved:02d}.jpg'), img)
            if finder == 'ball':
                hit = drone_aim.find_ball_image(img)
            elif finder == 'aruco':
                ids = tuple(i for i in self.p['aruco_ids'] if i >= 0)
                hit = drone_aim.find_aruco(img, self.p['aruco_dict'], ids)
            else:
                if self.p['colour_hsv'].strip().lower() in ('', 'glow', 'any'):
                    hit = drone_aim.find_glow(img)
                else:
                    hit = drone_aim.find_colour(
                        img, drone_aim.parse_hsv_ranges(self.p['colour_hsv']),
                        self.p['colour_min_area'])
        except Exception as e:          # noqa: BLE001 - a bad frame or no cv2: aim by LiDAR
            self.get_logger().error(f'drone: target finder failed: {e!r}')
            return None
        if hit is None:
            return None
        if finder == 'colour' and self.p['colour_above_middle'] and hit[1] > img.shape[0] / 2:
            # the ball hangs 6-13 deg above a level camera: a blob low in the picture is a
            # sign, a jacket or a mat
            self.log(f'drone: colour blob low in the picture (py {hit[1]:.0f}), ignored')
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
            if from_mission:
                self.step_out(opened, t0)
                y0 = self.yaw_or(y0)
                opened = self.open_side() if opened is not None else None
            first = ([0.0] if from_mission else []) + ([opened] if opened is not None else [])
            target = None                   # odom yaw of the target
            looks = drone_aim.search_yaws(first, self.p['search_step_deg'],
                                          self.p['search_span_deg'])
            if self.p['target_finder'] == 'lidar' or \
                    (self.p['target_finder'] == 'auto' and not self.p['image_topic']):
                # the Mid-360 sees all round: a couple of looks (the body hides some of the
                # back) and no more turning
                looks = looks[:3]
            for rel in looks:
                self.turn_to(y0 + rel, t0)
                self.still(self.p['look_dwell'], t0)
                yn = self.yaw_or(y0 + rel)
                self.log(f'drone: look {math.degrees(rel):+.0f} deg off the start heading, '
                         f'heading now {math.degrees(yn):.0f} deg (odom)')
                hint = drone_aim.wrap(y0 + opened - yn) if opened is not None else None
                b = self.target_bearing(time.monotonic() - 0.3, hint)
                if b is not None:
                    target = yn + b
                    break
                if self.p['target_finder'] == 'open_side':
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
                    target = self.yaw_or(target) + b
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
                    self.check(t0, fire_ok=True)
                    self.stop()
                    if self.p['confirm_timeout'] and \
                            time.monotonic() - asked > self.p['confirm_timeout']:
                        raise Cancelled('no fire command in time')
                    time.sleep(0.1)
            self.fire_now('aimed')
        except FiredByHand:
            self.stop()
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

    def fire_now(self, why):
        if not self.fire_lock.acquire(blocking=False):
            return
        try:
            self.stop()
            self.set_state('LAUNCHING')
            self.log(f'drone: LAUNCH ({why})')
            self.send_trigger()
            self.set_state('LAUNCHED')
        except Exception as e:          # noqa: BLE001
            self.set_state(f'FAILED:launch: {e}')
        finally:
            self.fire_lock.release()

    def send_trigger(self):
        mode = self.p['trigger']
        # one id per launch: the listener fires once per id, so a repeat can't fire twice
        launch_id = f'{time.time():.3f}'
        if mode == 'topic':
            for _ in range(max(1, int(self.p['trigger_repeat']))):
                self.trigger_pub.publish(String(data=json.dumps(
                    {'command': self.p['trigger_payload'], 'id': launch_id,
                     'token': self.p['trigger_token']})))
                time.sleep(0.2)
            self.log(f'drone: sent "{self.p["trigger_payload"]}" on {self.p["trigger_topic"]}')
        elif mode == 'http':
            body = json.dumps({'command': self.p['trigger_payload'], 'id': launch_id}).encode()
            req = urllib.request.Request(self.p['trigger_url'], data=body, method='POST',
                                         headers={'Content-Type': 'application/json',
                                                  'X-Launch-Token': self.p['trigger_token']})
            err = None
            for _ in range(3):          # same id: a retry after a lost reply can't fire twice
                try:
                    with urllib.request.urlopen(req, timeout=self.p['trigger_timeout']) as r:
                        self.log(f'drone: POST {self.p["trigger_url"]} -> {r.status}')
                        return
                except urllib.error.HTTPError:
                    raise
                except OSError as e:
                    err = e
                    time.sleep(0.3)
            raise err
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
        try:
            node.stop()
        except Exception:               # noqa: BLE001 - the context is gone at ctrl-c
            pass
        node.destroy_node()
        rclpy.try_shutdown()
