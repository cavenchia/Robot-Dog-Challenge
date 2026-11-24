"""fake_lite3: a kinematic stand-in for the Lite3 + its ROS drivers, for headless testing.

It behaves like the course robot as far as our code can tell:
  * /cmd_vel (best effort) is obeyed only in auto mode (/simple_cmd 0x21010C03), clamped to the
    Lite3 limits, and ignored 0.5 s after the last message.
  * /simple_cmd gait codes switch the gait. Each gait has a step-height and slope limit; going
    up or down a bigger edge, or a steeper slope, makes the dog "fall" (it stops for good and
    /sim/fault says why). Moving within 1 s of a gait switch is reported as a warning.
  * Publishes TF map->odom (fixed offset, like a localised robot) and odom->base_link,
    /leg_odom2, /imu/data (pitch/roll from the terrain), and a depth-camera PointCloud2
    raycast from the heightfield in camera_depth_optical_frame.
  * Fault injection for the recovery tests: during the first `stall_crossings` times the dog
    is put in a rough-terrain gait, it stops making forward progress after `stall_distance` m
    (like a foot catching the step edge). It can still walk backwards.
"""

import json
import math
import random
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import Header, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from transfer_interfaces.msg import MotionSimpleCMD
from lite3_obstacle_crossing.names import CELL_FILLS, thing_name

from .terrain_cells import NEW_CELLS
from .world import DepthCamera, World

AUTO, MANUAL = 0x21010C03, 0x21010C02
# name: (code, max step up/down in m, max slope in deg)
GAITS = {
    'flat_slow': (0x21010300, 0.04, 15),
    'flat_medium': (0x21010307, 0.04, 15),
    'flat_fast': (0x21010303, 0.03, 10),
    'flat_crawl': (0x21010406, 0.04, 15),
    # 22 cm: other teams step up the real test mazes' 20 cm box tiles in rugged General
    # (caven 2026-11-22); at 12 cm every box tile entry was a sim fall
    # 25 cm: caven 23 Nov, the real dog gets over the 24 cm pipe (on its 10 cm platform) in
    # rugged General with ~15 s of persistent full forward
    'rug_general': (0x21010401, 0.25, 30),
    'rug_grip': (0x21010402, 0.10, 40),
    'rug_h_step': (0x21010407, 0.155, 30),
}
CODE_TO_GAIT = {v[0]: k for k, v in GAITS.items()}
BODY_HEIGHT = 0.30
FEET = [(0.24, 0.13), (0.24, -0.13), (-0.24, 0.13), (-0.24, -0.13)]
# body outline samples (base_link frame): anything this much above the feet inside it is a
# collision (walls, posts, the terrain cells' side boards); the move is refused, so the dog
# stalls against it like the real one would
BODY = [(u, v) for u in (-0.30, -0.15, 0.0, 0.15, 0.30) for v in (-0.17, 0.0, 0.17)]
COLLIDE_HEIGHT = 0.30
WALL_FOOT = 0.30          # a foot step up this high is a wall, not a step: blocked


def rpy_to_quat(r, p, y):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def rpy_to_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


OPEN_SIGN = {'left': 1, 'right': -1}     # open_sides: a terrain cell in a turn, no wall there


def build_world(spec):
    """World from a scenario's obstacle list. Types are the thing names of docs/NAMING.md; the
    names used before 2026-11-06 (terrain_box, terrain_cell + fill) still load."""
    w = World()
    fills = {v: k for k, v in CELL_FILLS.items()}
    for o in spec:
        kind = thing_name(o)
        args = dict(o)
        del args['type']
        yaw = math.radians(args.pop('yaw_deg', 0.0))
        sides = args.pop('open_sides', None)
        w.open_sides = (args.get('width', 1.1), [OPEN_SIGN[x] for x in sides]) if sides else None
        w.lift = args.pop('lift', 0.0)
        if kind == 'stairs':
            w.add_stairs(args['x'], args['y'], yaw, base=args.get('base', 0.0))
        elif kind == 'terrain_triangles':
            w.add_terrain_triangles(args['x'], args['y'], yaw, args.get('width', 1.6),
                                    args.get('depth', 1.1))
        elif kind in fills:
            pt = args.get('pipe_top')
            w.add_terrain_cell(args['x'], args['y'], yaw, fills[kind],
                               args.get('width', 1.9), args.get('depth', 1.1),
                               None if pt is None else pt - w.lift)
        elif kind == 'terrain_blocks':
            w.add_terrain_blocks(args['x'], args['y'], yaw, args.get('width', 1.1),
                                 args.get('depth', 1.1), args.get('seed', 0),
                                 args.get('empty', 0.3), tuple(args.get('heights', (0.09, 0.19))))
        elif kind == 'terrain_troughs':
            w.add_terrain_troughs(args['x'], args['y'], yaw, args.get('width', 1.1),
                                  args.get('depth', 1.1))
        elif kind in NEW_CELLS:
            w.add_grid_cell(args['x'], args['y'], yaw, kind, args.get('width', 1.1),
                            args.get('depth', 1.1), args.get('seed', 0))
        elif kind == 'curtain':
            w.add_curtain(args['x'], args['y'], yaw, args.get('gap', 1.0))
        elif kind == 'floor_platform':
            w.add_platform(args['x'], args['y'], args.get('size', 1.0), args.get('height', 0.10))
        elif kind == 'wall':
            w.add_wall(args['x1'], args['y1'], args['x2'], args['y2'], args.get('height', 0.6),
                       args.get('thick', 0.05))
        else:
            raise ValueError(kind)
    w.open_sides = None
    w.lift = 0.0
    return w


class FakeLite3(Node):

    def __init__(self):
        super().__init__('fake_lite3')
        self.declare_parameter('world', '[]')                 # JSON list of obstacles
        self.declare_parameter('start', [0.0, 0.0, 0.0])      # x, y, yaw_deg in map
        self.declare_parameter('map_to_odom', [0.4, -0.2, 5.0])
        # false when SLAM (slam_toolbox) publishes map -> odom instead of this fixed transform
        self.declare_parameter('publish_map_odom', True)
        self.declare_parameter('start_auto', False)
        self.declare_parameter('cam_mount', [0.252, 0.0, 0.074, 20.0])   # x, y, z, pitch_down_deg
        self.declare_parameter('cloud_rate', 5.0)
        self.declare_parameter('odom_scale_error', 0.0)       # leg odometry under-reads by this
        self.declare_parameter('stall_crossings', 0)
        self.declare_parameter('stall_distance', 0.3)
        # box climbs in rugged General take 10-45 s on the real dog, not 5 s (caven's teleop bags
        # 22 Nov: blocks box 11 s, pipe 11-29 s, troughs box 35-46 s, up to 11 s stalled)
        self.declare_parameter('climb_delay', True)
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.world = build_world(json.loads(gp('world')))
        sx, sy, syaw = gp('start')
        self.x, self.y, self.yaw = float(sx), float(sy), math.radians(syaw)
        ox, oy, oyaw = gp('map_to_odom')
        self.m2o = (ox, oy, math.radians(oyaw))
        self.auto = gp('start_auto')
        self.gait = 'flat_slow'
        self.gait_switched_at = -10.0
        self.warned_switch = True
        self.cmd = (0.0, 0.0, 0.0)
        self.cmd_time = -10.0
        self.fault = None
        self.warnings = []
        self.gait_log = []
        self.cam = DepthCamera()
        self.cam_mount = gp('cam_mount')
        self.odom_scale = 1.0 - gp('odom_scale_error')
        self.odom_pose = self._map_to_odom(self.x, self.y, self.yaw)
        self.max_climb = 0.0
        self.turn_deg = 0.0             # all turning, and the part with a foot on terrain
        self.turn_on_terrain_deg = 0.0
        self.collisions = 0
        self.last_collision = -10.0
        self.foot_h = self._feet_heights()
        self.roll = self.pitch = 0.0
        self.z = float(np.mean(self.foot_h)) + BODY_HEIGHT   # on a 10 cm start platform too
        self.dt = 0.02
        self.last_step = None
        self.stall_crossings = gp('stall_crossings')
        self.stall_distance = gp('stall_distance')
        self.climb_delay = gp('climb_delay')
        self.climb = None       # (started, stall_s, speed_factor) while the front feet are up a box
        self.rough_count = 0          # times switched into a rug_* gait
        self.rough_forward = 0.0      # forward distance walked since then

        be = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, be)
        self.create_subscription(MotionSimpleCMD, '/simple_cmd', self.on_simple, 10)
        self.odom_pub = self.create_publisher(Odometry, '/leg_odom2', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 50)
        self.cloud_pub = self.create_publisher(PointCloud2, '/camera/depth/points',
                                               qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '/sim/status', 10)
        self.tfb = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        self._send_static()
        # physics and the (slow) raycast run in separate groups so the dog keeps moving smoothly
        self.create_timer(self.dt, self.step, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(1.0 / gp('cloud_rate'), self.publish_cloud,
                          callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(0.2, self.publish_status)
        self.get_logger().info(f'world: {self.world.obstacles}')

    # ------------------------------------------------------------- frames
    def _map_to_odom(self, x, y, yaw):
        ox, oy, oyaw = self.m2o
        dx, dy = x - ox, y - oy
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        return [c * dx - s * dy, s * dx + c * dy, yaw - oyaw]

    def _tf(self, parent, child, x, y, z, q):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = parent, child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = \
            float(x), float(y), float(z)
        (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z,
         t.transform.rotation.w) = q
        return t

    def _send_static(self):
        ox, oy, oyaw = self.m2o
        mx, my, mz, pitch_down = self.cam_mount
        frames = [self._tf('map', 'odom', ox, oy, 0.0, rpy_to_quat(0, 0, oyaw))] \
            if self.get_parameter('publish_map_odom').value else []
        self.static.sendTransform(frames + [
            self._tf('base_link', 'camera_link', mx, my, mz,
                     rpy_to_quat(0, math.radians(pitch_down), 0)),
            # optical: z forward, x right, y down
            self._tf('camera_link', 'camera_depth_optical_frame', 0, 0, 0,
                     rpy_to_quat(-math.pi / 2, 0, -math.pi / 2)),
        ])

    # ------------------------------------------------------------- inputs
    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.cmd_time = time.monotonic()

    def on_simple(self, msg):
        code = msg.cmd_code
        if code == AUTO:
            self.auto = True
        elif code == MANUAL:
            self.auto = False
        elif code in CODE_TO_GAIT:
            moving = time.monotonic() - self.cmd_time < 0.3 and max(map(abs, self.cmd)) > 0.02
            if moving:
                self.warnings.append(f'gait switch to {CODE_TO_GAIT[code]} while moving')
            if CODE_TO_GAIT[code].startswith('rug') and not self.gait.startswith('rug'):
                self.rough_count += 1
                self.rough_forward = 0.0
            self.gait = CODE_TO_GAIT[code]
            self.gait_switched_at = time.monotonic()
            self.warned_switch = False
            self.gait_log.append(self.gait)
            self.get_logger().info(f'gait -> {self.gait}')
        else:
            self.get_logger().warn(f'unknown simple_cmd {hex(code)}')

    # ------------------------------------------------------------- physics
    def _feet_heights(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        xs = [self.x + c * fx - s * fy for fx, fy in FEET]
        ys = [self.y + s * fx + c * fy for fx, fy in FEET]
        return np.array(self.world.height(np.array(xs), np.array(ys)), dtype=float)

    def _collides(self, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        xs = np.array([x + c * u - s * v for u, v in BODY])
        ys = np.array([y + s * u + c * v for u, v in BODY])
        ground = float(np.mean(self.foot_h)) if self.foot_h is not None else 0.0
        return int(np.sum((self.world.height(xs, ys) > ground + COLLIDE_HEIGHT) |
                          self.world.is_wall(xs, ys)))

    def _away(self, x, y, yaw, dx, dy):
        """Does (dx, dy) lead away from the body points that are in something?"""
        c, s = math.cos(yaw), math.sin(yaw)
        xs = np.array([x + c * u - s * v for u, v in BODY])
        ys = np.array([y + s * u + c * v for u, v in BODY])
        ground = float(np.mean(self.foot_h)) if self.foot_h is not None else 0.0
        m = (self.world.height(xs, ys) > ground + COLLIDE_HEIGHT) | self.world.is_wall(xs, ys)
        if not np.any(m):
            return False
        hx, hy = float(np.mean(xs[m])) - x, float(np.mean(ys[m])) - y
        return dx * hx + dy * hy < -0.5 * math.hypot(dx, dy) * math.hypot(hx, hy)

    def _climb_slow(self, vx):
        """Front feet up a box edge (front 10+ cm above the back) in rugged General: forward
        progress stalls for 0-10 s, then goes at 15-50 % of the commanded speed until the back
        feet are up too. 0.48 m of body at 0.10 m/s: 10-32 s plus the stall, like the real dog."""
        fh = self.foot_h
        rise = (fh[0] + fh[1]) / 2 - (fh[2] + fh[3]) / 2
        if self.gait != 'rug_general' or rise < 0.05:
            if self.climb is not None and rise < 0.05:
                self.get_logger().info(f'climb done in {time.monotonic() - self.climb[0]:.0f} s')
                self.climb = None
            return vx
        if self.climb is None:
            # box edges only (18-22 cm): the 10 cm features inside a tile stay quick, or a
            # tile was 4 min of climbs (3x5_real tr12 E)
            if rise < 0.15:
                return vx
            self.climb = (time.monotonic(), random.uniform(0.0, 10.0), random.uniform(0.12, 0.5))
            self.get_logger().info(f'climbing a {rise * 100:.0f} cm edge: stall '
                                   f'{self.climb[1]:.0f} s, then {self.climb[2] * 100:.0f} % speed')
        if vx <= 0:
            return vx
        if time.monotonic() - self.climb[0] < self.climb[1]:
            return 0.0
        return vx * self.climb[2]

    def step(self):
        now = time.monotonic()
        self.dt = min(0.1, now - self.last_step) if self.last_step else 0.02
        self.last_step = now
        vx = vy = wz = 0.0
        if self.fault is None and self.auto and time.monotonic() - self.cmd_time < 0.5:
            vx = max(-1.0, min(1.0, self.cmd[0]))
            vy = max(-0.5, min(0.5, self.cmd[1]))
            wz = max(-1.5, min(1.5, self.cmd[2]))
            if self.gait.startswith('rug') and self.rough_count <= self.stall_crossings:
                if self.rough_forward >= self.stall_distance and vx > 0:
                    if vx > 0.02:
                        self.get_logger().warn('injected stall: not moving forward',
                                               throttle_duration_sec=2.0)
                    vx = 0.0
                self.rough_forward += vx * self.dt
        if self.climb_delay and self.foot_h is not None:
            vx = self._climb_slow(vx)
        if max(abs(vx), abs(vy), abs(wz)) > 1e-3:
            since = time.monotonic() - self.gait_switched_at
            if since < 1.0 and not self.warned_switch:
                self.warned_switch = True
                self.warnings.append(f'moving {since:.2f}s after switching to {self.gait}')
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            dx, dy = (c * vx - s * vy) * self.dt, (s * vx + c * vy) * self.dt
            # refused if it pushes further into something; moving out of a touch is allowed
            # (the real dog slides off; refusing every move left the sim dog stuck for good)
            hit = self._collides(self.x + dx, self.y + dy, self.yaw + wz * self.dt)
            now_hit = self._collides(self.x, self.y, self.yaw)
            # touching and moving straight away from what it touches is a slide off too (4x5
            # round 21 seed 309: a body corner on a wall end, every side-step refused)
            away = now_hit and hit == now_hit and abs(wz) < 1e-3 and \
                self._away(self.x, self.y, self.yaw, dx, dy)
            # in contact for over 5 s: a move that goes no deeper is a slide along it. The
            # pose stayed exactly put in a touch for 250 s and 13 collisions (4x6b_boards
            # round 152 seed 516), a sim artifact
            if now_hit:
                self.contact_since = getattr(self, 'contact_since', None) or time.monotonic()
            else:
                self.contact_since = None
            slide = now_hit and hit <= now_hit and \
                time.monotonic() - (self.contact_since or time.monotonic()) > 5.0
            if hit and hit >= max(1, now_hit) and not away and not slide:
                now_c = time.monotonic()
                if now_c - self.last_collision > 3.0:
                    self.collisions += 1
                    self.warnings.append(f'collision at ({self.x:.2f},{self.y:.2f})')
                    self.get_logger().warn(f'collision at ({self.x:.2f},{self.y:.2f}) (body, '
                                           f'yaw {math.degrees(self.yaw) % 360:.0f}, '
                                           f'cmd vx {vx:+.2f} vy {vy:+.2f} wz {wz:+.2f})')
                self.last_collision = now_c
                dx = dy = 0.0
                vx = vy = wz = 0.0
            elif (dx or dy or wz) and self.foot_h is not None:
                # a foot moving onto a wall top (30 cm+ up) is a foot against the wall: the
                # real dog is stopped there, it doesn't climb 54 cm and fall (4x6c round 116
                # seed 515: a 0.15 m back-off pinned by a wall end scored as a fall)
                # against the feet where they are now, not self.foot_h: a stale foot_h (set
                # before a teleport or reset) latched every move at the start (4x6c r121 511)
                ox, oy, oyaw = self.x, self.y, self.yaw
                now_h = self._feet_heights()
                self.x, self.y, self.yaw = ox + dx, oy + dy, oyaw + wz * self.dt
                up = float(np.max(self._feet_heights() - now_h))
                self.x, self.y, self.yaw = ox, oy, oyaw
                if up > WALL_FOOT:
                    now_c = time.monotonic()
                    if now_c - self.last_collision > 3.0:
                        self.collisions += 1
                        self.warnings.append(f'collision at ({self.x:.2f},{self.y:.2f})')
                        self.get_logger().warn(f'collision at ({self.x:.2f},{self.y:.2f}) '
                                               f'(a foot against a wall, yaw '
                                               f'{math.degrees(self.yaw) % 360:.0f})')
                    self.last_collision = now_c
                    dx = dy = 0.0
                    vx = vy = wz = 0.0
            self.x += dx
            self.y += dy
            self.yaw += wz * self.dt
            turned = abs(math.degrees(wz * self.dt))
            self.turn_deg += turned
            fh = self.foot_h          # a flat 10 cm platform is floor, not terrain
            if float(np.max(fh) - np.min(fh)) > 0.02 or float(np.max(fh)) > 0.12:
                self.turn_on_terrain_deg += turned
            # leg odometry: integrates body velocity, optionally under-reading
            oc, osn = math.cos(self.odom_pose[2]), math.sin(self.odom_pose[2])
            k = self.odom_scale
            self.odom_pose[0] += (oc * vx - osn * vy) * self.dt * k
            self.odom_pose[1] += (osn * vx + oc * vy) * self.dt * k
            self.odom_pose[2] += wz * self.dt
            new_h = self._feet_heights()
            jump = new_h - self.foot_h
            self.foot_h = new_h
            _, limit, max_slope = GAITS[self.gait]
            worst = float(np.max(np.abs(jump)))
            self.max_climb = max(self.max_climb, worst)
            if worst > limit:
                self.fall(f'{worst * 100:.0f} cm edge in gait {self.gait} '
                          f'(limit {limit * 100:.0f} cm) at ({self.x:.2f},{self.y:.2f})')
            front = (new_h[0] + new_h[1]) / 2
            back = (new_h[2] + new_h[3]) / 2
            left = (new_h[0] + new_h[2]) / 2
            right = (new_h[1] + new_h[3]) / 2
            self.pitch = -math.atan2(front - back, 0.48)
            self.roll = math.atan2(left - right, 0.26)
            self.z = float(np.mean(new_h)) + BODY_HEIGHT
            slope = math.degrees(max(abs(self.pitch), abs(self.roll)))
            c, s_ = math.cos(self.yaw), math.sin(self.yaw)
            fxs = [self.x + c * a - s_ * b for a, b in FEET]
            fys = [self.y + s_ * a + c * b for a, b in FEET]
            if bool(np.any(self.world.on_bar(np.array(fxs), np.array(fys)))):
                max_slope += 12      # a foot on the pipe: a moment's pitch, not a fall
            if slope > max_slope + 1 and self.fault is None:
                self.fall(f'{slope:.0f} deg slope in gait {self.gait} (limit {max_slope})')
        self.publish_state(vx, vy, wz)

    def fall(self, why):
        if self.fault is None:
            self.fault = why
            self.get_logger().error(f'FALL: {why}')

    # ------------------------------------------------------------- outputs
    def publish_state(self, vx, vy, wz):
        ox, oy, oyaw = self.odom_pose
        q = rpy_to_quat(self.roll, self.pitch, oyaw)
        self.tfb.sendTransform(self._tf('odom', 'base_link', ox, oy, self.z, q))
        od = Odometry()
        od.header.stamp = self.get_clock().now().to_msg()
        od.header.frame_id, od.child_frame_id = 'odom', 'base_link'
        od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = ox, oy, self.z
        (od.pose.pose.orientation.x, od.pose.pose.orientation.y, od.pose.pose.orientation.z,
         od.pose.pose.orientation.w) = q
        od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.angular.z = vx, vy, wz
        self.odom_pub.publish(od)
        imu = Imu()
        imu.header.stamp = od.header.stamp
        imu.header.frame_id = 'base_link'
        imu.orientation = od.pose.pose.orientation
        self.imu_pub.publish(imu)

    def publish_cloud(self):
        mx, my, mz, pitch_down = self.cam_mount
        R_body = rpy_to_matrix(self.roll, self.pitch, self.yaw)
        cam_pos = np.array([self.x, self.y, self.z]) + R_body @ np.array([mx, my, mz])
        R_cam = R_body @ rpy_to_matrix(0, math.radians(pitch_down), 0)
        R_opt = R_cam @ rpy_to_matrix(-math.pi / 2, 0, -math.pi / 2)
        pts = self.cam.capture(self.world, cam_pos, R_opt).astype(np.float32)
        h = Header()
        h.stamp = self.get_clock().now().to_msg()
        h.frame_id = 'camera_depth_optical_frame'
        msg = PointCloud2(header=h, height=1, width=len(pts), is_bigendian=False,
                          is_dense=True, point_step=12, row_step=12 * len(pts))
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate('xyz')]
        msg.data = pts.tobytes()
        self.cloud_pub.publish(msg)

    def publish_status(self):
        self.status_pub.publish(String(data=json.dumps({
            'x': self.x, 'y': self.y, 'yaw_deg': math.degrees(self.yaw),
            'gait': self.gait, 'auto': self.auto, 'fault': self.fault,
            'warnings': self.warnings[-20:], 'gait_log': self.gait_log,
            'max_edge': self.max_climb, 'collisions': self.collisions,
            'turn_deg': self.turn_deg, 'turn_on_terrain_deg': self.turn_on_terrain_deg})))


def main():
    rclpy.init()
    node = FakeLite3()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
