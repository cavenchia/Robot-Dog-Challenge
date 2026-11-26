"""crossing_manager: the CrossObstacle action server.

For one obstacle from /obstacles it runs:

  NAV_TO_PRESTAGE  Nav2 drives to a pose nav_standoff in front of the entry, facing it.
  SQUARE_UP        Holonomic P control on the live (still updating) obstacle track until the
                   dog is centred on the entry, facing straight in, at nav_standoff.
                   This is done from ~1 m because the depth camera can't see the step edge
                   when the nose is right at it.
  APPROACH         Drive straight forward on odometry to cross_standoff (nose close to the edge).
  SETTLE           Zero velocity for settle_time.
  SWITCH_GAIT      Send the crossing gait on /simple_cmd, wait gait_switch_wait.
  CROSS            Drive each segment straight on odometry, holding heading, slowly.
                   Aborts on tilt over max_tilt_deg or timeout.
  SETTLE, SWITCH_BACK to the flat gait. Publishes the id on /obstacle_crossed.
  LOOK             Stand still for look_time in the new cell, SLAM running again: the map
                   catches up, the legs settle, the detector and scene understanding get a
                   steady view before the mission moves on. Then DONE.

Every state publishes /cmd_vel continuously (zero when holding) so the dog never sees a gap.

Failure recovery (one crossing goal makes up to cross_attempts attempts):
  * Nav2 fails or times out: retried nav_retries times, backing the pre-stage pose off.
  * Square-up times out (obstacle lost): the whole attempt is retried.
  * APPROACH or CROSS stalls (no progress for stall_time) or times out: if the dog has gone
    no more than backout_max_dist onto the obstacle, it BACKS OUT straight along its own line
    in the same gait, switches to the flat gait and tries again from Nav2. Further on than
    that, or on too much tilt, it stops, stays in its gait and waits for a person (backing
    down a whole flight of stairs on its own is riskier than standing still).
  * /manual_override True: stops publishing /cmd_vel at once, cancels Nav2 and aborts the
    goal with "manual override". The mission runner decides what happens next.
"""

import copy
import collections
import math
import re
import os
import threading
import time
from types import SimpleNamespace

import numpy as np
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String, UInt32
import tf2_ros

from nav2_msgs.action import NavigateToPose
from transfer_interfaces.msg import MotionSimpleCMD
from lite3_obstacle_msgs.action import CrossObstacle
from lite3_obstacle_msgs.msg import ObstacleArray

from . import lite3_commands as cmds

LEDGE_TYPES = ('terrain_triangles', 'terrain_blocks', 'stairs')
from .override import OverrideListener
from .geometry import quat_to_roll_pitch, wrap_angle
from .explore import Grid, fit_standoff, free_distance, free_standoff
# opt-in two-phase box-tile step-up: H-Step until base_link is this many m past the entry
# edge, then rugged General (LITE3_HSTEP_FRONT=0.05; unset = off, one gait as before)
_hs = os.environ.get('LITE3_HSTEP_FRONT', '').strip().lower()
# ('on'/'true' = 0.45: all four feet up before the switch, caven 2026-11-25 "go" after the
# 0.05 run's front feet slid back off the triangles during the 3.5 s hold and it fell)
HSTEP_FRONT = None if _hs in ('', 'false', 'off', '0', 'no') else \
    (0.45 if _hs in ('on', 'true', 'yes') else float(_hs))
from .obstacle_types import (BOX_STEP, BOX_TILES, STEPUP_SPEED, Segment, cap_plan, is_step_up,
                             load_config, step_up_gait)
from .ros_utils import (init_keep_context_on_signal, lookup_xyyaw, lookup_z_tilt,
                        lookup_nose_pitch,
                        make_pose_stamped,
                        pose_xyyaw, to_robot_frame, velocity_qos, simple_cmd_qos)
# tile to tile through the curtain allowed (caven 2026-11-23); LITE3_BOX_TO_BOX=false refuses it
BOX_TO_BOX = os.environ.get('LITE3_BOX_TO_BOX', 'true').lower() not in ('false', '0', 'no')
# a step-up crossing that stalls at 0.10 m/s: one push at this speed for up to 20 s before
# giving up (caven 2026-11-23: the real dog got over the 34 cm pipe only with ~15 s of full
# joystick forward). LITE3_STALL_PUSH=0 turns it off
STALL_PUSH = float(os.environ.get('LITE3_STALL_PUSH', '0.3') or 0.0)
# opt-in (off until caven says yes): stop the crossing's own approach when the roll rises this
# many degrees above where it started (L tr467: the approach drove onto another tile's edge and
# rolled to 21). Roll only: a step-up's approach may pitch up legitimately.
APPROACH_ROLL_STOP = float(os.environ.get('LITE3_APPROACH_ROLL_STOP', '0') or 0.0)
STAIRS_APPROACH_PITCH = float(os.environ.get('LITE3_STAIRS_APPROACH_PITCH', '6.0'))  # deg
# the H-Step stairs crossing gets the same push (sim R5 trial 2: three stairs crossings stalled
# 0.38, 0.47 and 0.95 of 1.30 m up and waited for a person until time ran out);
# LITE3_STAIRS_PUSH=false keeps the stairs out of it. The AI stairs gait has no stall rule
STAIRS_PUSH = os.environ.get('LITE3_STAIRS_PUSH', 'true').strip().lower() not in ('false', '0', 'no')
# caven 2026-11-25 card: a tile reading a first step over this is never stairs-shaped
# a tile-like track not in view from the pre-stage pose: squared up and approached on its last
# pose (true) or the attempt retried (false, since 26 Nov: those approaches ended on the edge)
# real dog (robot.launch.py sets it): no sim-made refusal vetoes the curtain or the stairs
# outright (live testing 26 Nov: curtains 2/24/26 and stairs 17/18 given up on refusals)
MUSTDO_FIRST = os.environ.get('LITE3_MUSTDO_FIRST', 'false').lower() in ('1', 'true', 'on')
BLIND_TILE_APPROACH = os.environ.get('LITE3_BLIND_TILE_APPROACH', 'false').lower() in \
    ('true', '1', 'yes')
STAIRS_SHAPED_MAX_STEP = float(os.environ.get('LITE3_STAIRS_SHAPED_MAX_STEP', '0.22') or 0.22)


NOT_PASSABLE = 'did not give way'   # in the result message: the explorer drops that obstacle



def local_wall_axis(grid, x, y, a0, radius=1.5, span_deg=12.0, min_deg=2.0, gain=1.15):
    """The direction of the walls on the map within radius m of (x, y), as an angle near a0
    (or a0 + k*90 deg): the one, a0 +- span_deg, along which the occupied cells line up best
    (sharpest 5 cm histograms across both axes). None if it is under min_deg off a0, or no
    better than a0 by the factor gain, or there are too few walls."""
    rows, cols = np.nonzero(grid.data >= 65)
    if len(rows) == 0:
        return None
    X, Y = grid.xy(rows, cols)
    near = np.hypot(X - x, Y - y) < radius
    if int(near.sum()) < 30:
        return None
    X, Y = X[near] - x, Y[near] - y

    def score(a):
        c, s_ = math.cos(a), math.sin(a)
        tot = 0.0
        for v in (-s_ * X + c * Y, c * X + s_ * Y):
            h = np.bincount(np.floor((v + radius) / 0.05).astype(int))
            tot += float(np.sum(h.astype(float) ** 2))
        return tot
    base = score(a0)
    best_a, best = a0, base
    for k in np.arange(-span_deg, span_deg + 0.01, 1.0):
        a = a0 + math.radians(float(k))
        sc = score(a)
        if sc > best:
            best_a, best = a, sc
    if abs(best_a - a0) < math.radians(min_deg) or best < gain * base:
        return None
    return best_a

class Aborted(Exception):
    """Stop the crossing. Needs a person (or the mission) to decide what next."""


class Retryable(Aborted):
    """Failed before or early in the crossing: safe to back out `backout` m and try again."""

    def __init__(self, msg, backout=0.0):
        super().__init__(msg)
        self.backout = backout


class Overridden(Aborted):
    """A person took control (/manual_override)."""

    def __init__(self, msg='manual override'):
        super().__init__(msg)


def clamp(v, lim):
    return max(-lim, min(lim, v))


class CrossingManager(Node):

    def __init__(self):
        super().__init__('crossing_manager')
        P = self.declare_parameter
        P('config_file', '')
        P('global_frame', 'map')
        P('odom_frame', 'odom')
        P('robot_frame', 'base_link')
        P('cmd_vel_topic', '/cmd_vel')
        P('cmd_vel_best_effort', False)
        P('imu_topic', '/imu/data')
        P('nav2_action', 'navigate_to_pose')
        P('use_nav2', True)
        P('nav_retries', 2)
        # move the pre-stage pose this much further back per retry. Negative: nearer. In a 1.2 m
        # corner cell the pose is tight against the wall behind, and backing off made it worse
        # (grid course seed 2, 2026-11-10); 0.85 / 0.70 / 0.55 m all stay beyond cross_standoff
        P('nav_retry_backoff', -0.15)
        P('nav_timeout', 25.0)        # s; a stuck goal costs the 5-minute clock (35 s left no time
        # for the straight drive inside the mission's 60 s per crossing: 4x6 rounds 30-39)
        P('nav_standoff', 0.85)         # base_link to face when squaring up (m); 1.1 put the
        # tail in the wall of a 1.2 m corner cell before the obstacle (grid course, 2026-11-10)
        P('cross_standoff', 0.45)       # base_link to face when the crossing starts (m)
        # Stop a crossing short of a wall the SLAM map shows straight ahead: the nose stays this
        # far from it. A terrain cell often has a wall or a corner right behind it (the lab sample
        # layout); the planned crossing (depth + half the dog + exit_margin) drove into it.
        # Negative turns it off. Never for push-through obstacles (a curtain is in the scan).
        P('wall_clearance', 0.15)
        P('map_topic', '/map')
        P('square_tol_lateral', 0.03)
        P('square_tol_dist', 0.05)
        P('square_tol_yaw_deg', 2.5)
        P('square_hold_time', 1.0)      # must stay inside tolerance this long
        # ...and the obstacle track must hold still meanwhile: a young track seen at an angle
        # still moves as it averages new views, and squaring up on it left the dog 10 deg off
        P('square_settle_dist', 0.02)
        P('square_settle_yaw_deg', 1.0)
        P('square_timeout', 25.0)
        # give up sooner when the track is never seen from the pre-stage pose at all: a false
        # track (a wall foot read as a stair) cost 3 x 25 s per try in the grid course sims
        P('square_lost_timeout', 8.0)
        # Terrain cells back to back: a track deeper than this is several cells in a row, crossed
        # in one go, never stopping or turning in between, in multi_cell_gait (the highest-step
        # gait, safe on any of them). After a crossing, a track found straight ahead within
        # reach of the front feet is crossed on in the same way (chain_max times at most).
        P('multi_cell_depth', 1.4)
        P('multi_cell_gait', 'rug_h_step')
        P('multi_cell_speed', 0.08)
        P('chain_max', 3)
        # gait to walk in between crossings ('' = flat_gait from obstacles.yaml). rug_general
        # (12 cm) on courses that are mostly terrain: Nav2 can drive onto a low cell the
        # detector hasn't typed yet, and the flat gait falls off a 4 cm edge.
        P('walk_gait', '')
        P('cross_budget', 360.0)
        P('direct_max', 2.5)           # drive to the pre-stage pose ourselves if Nav2 can't, this close        # stop retrying one goal after this (s); mission gives 400
        P('track_fresh_time', 1.5)      # track must have been seen this recently to servo on it
        P('retarget_dist', 1.0)         # switch to a fresh track this close if ours goes stale
        P('square_kx', 0.8)
        P('square_ky', 0.8)
        P('square_kyaw', 1.2)
        P('square_max_vx', 0.15)
        P('square_max_vy', 0.10)
        P('square_max_wz', 0.35)
        P('approach_speed', 0.10)
        # 2.0 (was 1.0): caven 2026-11-21, the real dog flipped going from a terrain cell to
        # lab-floor height and back without time to stabilise
        P('settle_time', 2.0)
        # on a terrain cell or the stairs, a turn on the spot goes in steps of at most this
        # much with a stand between (caven 2026-11-21: "only turn in small bouts so the dog can
        # stabilise"; the mission's own turns already do). 558 r613 B: an 83 deg turn on the
        # spot on terrain_blocks before a crossing, "fall: 35 deg slope in gait rug_h_step"
        P('terrain_turn_max_deg', 30.0)
        P('terrain_turn_pause', 1.2)
        P('look_time', 3.0)             # stand still after every crossing (state LOOK)
        P('gait_switch_wait', 1.5)
        P('cmd_rate', 20.0)
        P('heading_kp', 1.0)            # heading hold during straight drives
        P('lateral_kp', 0.5)            # line hold during straight drives (0 disables)
        P('max_correction_wz', 0.25)
        P('max_correction_vy', 0.05)
        P('max_tilt_deg', 35.0)
        P('cross_timeout_factor', 3.0)  # segment timeout = distance / speed * factor + extra
        P('cross_timeout_extra', 10.0)
        P('cross_attempts', 3)          # whole attempts per goal (Nav2 .. cross)
        P('stall_time', 8.0)            # no progress for this long while driving = stalled
        P('stall_progress', 0.02)       # (m) what counts as progress
        # a ~20 cm box tile (entry over 15 cm) gets this long instead: stepped up slowly in
        # rugged General, tried longer than expected (caven 2026-11-22)
        P('stepup_stall_time', 20.0)
        P('backout_max_dist', 0.35)     # back out automatically only if no further on than this
        P('backout_margin', 0.05)       # back out this much further than we went in
        P('backout_speed', 0.08)
        P('ensure_auto_mode', False)    # send lite3_auto before moving
        P('dry_run', False)             # log gait switches but don't send them
        # CURTAIN_CHECK (curtain.py, docs/CURTAIN_FUNCTION.md): ask the camera whether a curtain
        # really is one before pushing through. 'vlm' (the course gateway), 'sim' (scenario
        # ground truth, for Gazebo) or 'off'
        P('curtain_check', 'vlm')
        # compressed: the raw colour image is ~200 Mbit/s per subscriber from the NUC (2026-11-20:
        # every NUC topic a VC node subscribes to is its own copy; see ROBOT_BRINGUP.md)
        P('curtain_image_topic', '/camera/color/image_raw/compressed')
        # the Lab 6 gateway; the path is a guess until checked against the lab's client.py
        P('vlm_url', 'http://192.168.10.141:8000/analyze')
        P('vlm_group', 'group14_a141')     # booklet v5: same id as the scoring server
        P('vlm_timeout', 8.0)
        P('curtain_truth', '')          # sim: the scenario yaml with the real curtains
        P('curtain_check_error', 0.05)  # sim: how often the stand-in VLM answers wrong
        P('curtain_check_time', 5.0)    # sim: seconds the stand-in VLM takes
        # AI gait for the stairs (course staff 2026-11-17: allowed ONLY on the stairs, in at most
        # 1 cell before and out at most 1 cell after). Off until the TA has unlocked AI on unit 07
        # and ai_gait_test has passed. STAIRS (stairs.py) uses it only on a stairs track that
        # passes its label checks; anything else crosses in REG/RUG gaits as before.
        # The node default stays False so the sims (which can't do AI, and don't load
        # robot_params.yaml) keep crossing stairs in H-Step; the real-dog launch turns it on.
        P('stairs_ai', False)
        P('stairs_ai_speed', 0.40)      # m/s in AI (caven 26 Nov: up to 1 m/s is fine; stairs.py caps it at 1.0)
        P('ai_enter_wait', 2.0)         # s standing still after Enter AI
        P('ai_exit_wait', 2.0)          # s standing still after Exit AI, before auto mode
        # Pause SLAM (slam_toolbox) while the dog is tilted on an obstacle: tilted LiDAR scans
        # draw false walls and shift the map. '' disables. Skipped quietly without slam_toolbox.
        P('slam_pause_service', '/slam_toolbox/pause_new_measurements')
        # Optionally clear Nav2's local costmap after each crossing (ghosts the camera marks while
        # the body pitches). Off: in Gazebo a clear also wiped the detector's known_layer for
        # 10-20 s, and the stairs just crossed were missing from the local costmap.
        # Nav2 costmaps cleared after each crossing (comma separated, '' = none): tilted clouds
        # while on a cell draw ghost obstacles that boxed the dog in (Gazebo, tight grid round 3)
        P('clear_costmap_service', '/local_costmap/clear_entirely_local_costmap,'
                                   '/global_costmap/clear_entirely_global_costmap')

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.p = {n: gp(n) for n in self._parameters}
        cfg = self.p['config_file']
        if not cfg:
            raise RuntimeError('config_file parameter (obstacles.yaml) is required')
        self.config = load_config(cfg)

        self.cb = ReentrantCallbackGroup()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, self.p['cmd_vel_topic'],
                                             velocity_qos(self.p['cmd_vel_best_effort']))
        self.simple_pub = self.create_publisher(MotionSimpleCMD, '/simple_cmd', simple_cmd_qos())
        self.crossed_pub = self.create_publisher(UInt32, '/obstacle_crossed', 10)
        self.state_pub = self.create_publisher(String, '~/state', 10)
        self.create_subscription(ObstacleArray, '/obstacles', self.on_obstacles, 10,
                                 callback_group=self.cb)
        self.create_subscription(Imu, self.p['imu_topic'], self.on_imu, 50,
                                 callback_group=self.cb)
        self.junction_looks = {}        # track id -> (time, [map yaws]) from the mission
        self.create_subscription(String, '/mission/junction_look', self.on_junction_look, 10,
                                 callback_group=self.cb)
        self.map = None
        self.grid = None                # the mission's course grid (/mission/grid)
        self.create_subscription(
            String, '/mission/grid', self.on_grid,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE), callback_group=self.cb)
        self.written_off = set()        # tracks the mission wrote off as walls
        self.create_subscription(
            String, '/mission/written_off', self.on_written_off,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE), callback_group=self.cb)
        self.t_goal = time.monotonic()
        self.create_subscription(
            OccupancyGrid, self.p['map_topic'], lambda m: setattr(self, 'map', m),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE), callback_group=self.cb)
        # the detector's measured step edges (on_box's footprint branch needs one near)
        self.step_edges = None
        self.step_edges_t = 0.0
        self.create_subscription(OccupancyGrid, '/lite3_nav/step_edges', self.on_step_edges, 10,
                                 callback_group=self.cb)
        self.nav = ActionClient(self, NavigateToPose, self.p['nav2_action'],
                                callback_group=self.cb)
        self.obstacles = None
        self.curtain_image = None
        self.curtain_verdicts = {}      # (x, y) rounded to 0.5 m -> CURTAIN_CHECK's answer
        if self.p['curtain_check'] == 'vlm' and self.p['curtain_image_topic']:
            # only while a photo is wanted (the curtain check): see camera_feed
            from .camera_feed import CameraFeed
            self.camera = CameraFeed(self, self.p['curtain_image_topic'], self.cb)
        self.tilt = (0.0, 0.0)
        self.busy = threading.Lock()
        self.state = 'IDLE'
        self.current_gait = None
        self.in_ai = False              # True from Enter AI until Exit AI has been sent
        self.ai_lock = threading.Lock()
        self.shutting_down = False
        self.ai_leaving = False         # True while exit_ai runs
        self.ai_guard = None            # set by STAIRS: where AI began and how far it may go
        self.create_timer(0.2, self.check_ai_guard, callback_group=self.cb)
        self.last_along = 0.0
        self.override = OverrideListener(self, self.cb, on_change=self.on_override)
        self.slam_paused = False
        self.slam_client = None
        self.hold_pub = self.create_publisher(
            Bool, '/slam/hold', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                           reliability=ReliabilityPolicy.RELIABLE))
        if self.p['slam_pause_service']:
            try:
                from slam_toolbox.srv import Pause
                self.slam_client = self.create_client(Pause, self.p['slam_pause_service'],
                                                      callback_group=self.cb)
                self._pause_req = Pause.Request
            except ImportError:
                self.get_logger().info('slam_toolbox not installed: SLAM is not paused while crossing')
        self.clear_clients = []
        names = [n.strip() for n in self.p['clear_costmap_service'].split(',') if n.strip()]
        if names:
            try:
                from nav2_msgs.srv import ClearEntireCostmap
                self.clear_clients = [self.create_client(ClearEntireCostmap, n,
                                                         callback_group=self.cb) for n in names]
                self._clear_req = ClearEntireCostmap.Request
            except ImportError:
                pass
        self.gait_by_code = {c: n for n, c in self.config.gaits.items()}
        # track gait changes made by anyone (mission gait steps, the teleop)
        self.create_subscription(MotionSimpleCMD, '/simple_cmd', self.on_simple_cmd, 10,
                                 callback_group=self.cb)
        self.server = ActionServer(
            self, CrossObstacle, 'cross_obstacle', self.execute,
            goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.cb)
        self.get_logger().info('ready: action /cross_obstacle')

    # ---------------------------------------------------------------- inputs
    def on_obstacles(self, msg):
        self.obstacles = msg
        # the last state of every track by id: an unconfirmed "stairs?" is dropped by the
        # detector a few seconds after it goes out of view, and the mission's "cross it from its
        # line-up spot" then aborted with "no matching confirmed obstacle" (542 r355 F b: 60 s)
        mem = self.__dict__.setdefault('track_memory', {})
        now = time.monotonic()
        for o in msg.obstacles:
            mem[o.id] = (now, o)

    def on_imu(self, msg):
        q = msg.orientation
        self.tilt = quat_to_roll_pitch(q.x, q.y, q.z, q.w)
        if BOX_TILES and max(abs(self.tilt[0]), abs(self.tilt[1])) >= math.radians(8.0):
            # where the body was tilted 8+ deg: a tile or edge the detector may never track
            # (trial 1's 10 cm troughs ribs). The direct drive keeps off them (tilted_on_line)
            now = time.monotonic()
            if now - getattr(self, 'tilt_spot_t', 0.0) > 0.5:
                self.tilt_spot_t = now
                try:
                    r = self.robot(self.p['global_frame'])
                except Exception:
                    r = None
                if r is not None:
                    spots = self.__dict__.setdefault('tilt_spots', collections.deque(maxlen=400))
                    spots.append((now, r[0], r[1]))

    def tilted_on_line(self, x, y, heading, d):
        """A spot the body was tilted 8+ deg at in the last 240 s within 0.25 m of the line
        from (x, y) along heading for d m, not counting 0.30 m round the start (the dog may
        stand on one). E tr519 t1: the direct drive to terrain_cell 4's pre-stage ran 1.1 m up
        the untracked troughs over two Nav2 pitch-up stops of its own, tilt 21 at the far edge."""
        now = time.monotonic()
        c, s_ = math.cos(heading), math.sin(heading)
        for t, px, py in getattr(self, 'tilt_spots', ()):
            if now - t > 240.0 or math.hypot(px - x, py - y) < 0.30:
                continue
            a = c * (px - x) + s_ * (py - y)
            b = -s_ * (px - x) + c * (py - y)
            if 0.0 < a < d + 0.2 and abs(b) < 0.25:
                return (px, py)
        return None

    def on_goal(self, _):
        if self.override.engaged:
            self.get_logger().warn('goal rejected: manual override engaged')
            return GoalResponse.REJECT
        return GoalResponse.REJECT if self.busy.locked() else GoalResponse.ACCEPT

    def on_override(self, engaged):
        if engaged:
            self.state_pub.publish(String(data='MANUAL_OVERRIDE'))

    def on_simple_cmd(self, msg):
        if msg.cmd_code == cmds.AI_ENTER:
            self.in_ai = True           # also when the teleop or a test tool sent it
        elif msg.cmd_code == cmds.AI_EXIT:
            self.in_ai = False
        name = self.gait_by_code.get(msg.cmd_code)
        if name is not None and name != self.current_gait:
            if self.current_gait is not None:
                self.get_logger().info(f'gait is now {name}')
            self.current_gait = name

    # ---------------------------------------------------------------- helpers
    def set_state(self, s, gh=None, progress=0.0):
        if s != self.state:
            self.get_logger().info(f'state {self.state} -> {s}')
        self.state = s
        self.state_pub.publish(String(data=s))
        if gh is not None:
            fb = CrossObstacle.Feedback()
            fb.state = s
            fb.progress = float(progress)
            gh.publish_feedback(fb)

    def send_vel(self, vx=0.0, vy=0.0, wz=0.0):
        if self.override.engaged:
            return          # the operator drives; never fight the teleop
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(wz)
        self.cmd_pub.publish(t)

    def send_code(self, code, label):
        self.get_logger().info(f'/simple_cmd {label} ({hex(code)})'
                               + (' [dry run, not sent]' if self.p['dry_run'] else ''))
        if not self.p['dry_run']:
            if not cmds.wait_for_subscriber(self.simple_pub, 3.0, self.get_logger(), self):
                raise Aborted('/simple_cmd has no subscriber, gait not sent')
            self.simple_pub.publish(cmds.simple_cmd(MotionSimpleCMD, code))

    def switch_gait(self, name, gh):
        self.set_state(f'SWITCH_GAIT:{name}', gh)
        self.hold(self.p['settle_time'], gh)
        self.send_code(self.config.gaits[name], name)
        self.current_gait = name
        self.hold(self.p['gait_switch_wait'], gh)

    def hstep_switch(self, seg, gh):
        """The two-phase step-up's H-Step -> rugged General switch, fully on the tile (caven
        2026-11-25): on in H-Step until level, the full settle_time, the code, gait_switch_wait; if the
        nose drops 5+ deg or the body slides back 5+ cm during it, the hold ends and the rest
        is driven on at once (in H-Step if the code was not sent yet). Returns the segment to
        drive."""
        p = self.p
        f = p['global_frame']
        r0 = self.robot(f)
        pu0 = lookup_nose_pitch(self.tf_buffer, f, p['robot_frame'])
        period = 1.0 / p['cmd_rate']

        def sliding():
            r = self.robot(f)
            pu = lookup_nose_pitch(self.tf_buffer, f, p['robot_frame'])
            if pu0 is not None and pu is not None and pu0 - pu >= math.radians(5.0):
                return f'nose dropped {math.degrees(pu0 - pu):.0f} deg'
            if r0 is not None and r is not None and \
                    -(math.cos(r0[2]) * (r[0] - r0[0]) + math.sin(r0[2]) * (r[1] - r0[1])) >= 0.05:
                return 'slid back 5+ cm'
            return None

        def hold_watch(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                self.check_cancel(gh)
                self.send_vel()
                why = sliding()
                if why is not None:
                    return why
                time.sleep(period)
            return None

        # fully on the tile first (caven 2026-11-25: "keep H-step on until the dog is fully on
        # the terrain tile ... then switch back to general and perform the 2s stop"): the body
        # centre is HSTEP_FRONT past the edge here; while the nose still points up 5+ deg (hind
        # feet not up yet) on in H-Step, 5 cm at a time, up to 0.30 m more
        extra = 0.0
        while extra < 0.30 - 1e-6:
            pu_ = lookup_nose_pitch(self.tf_buffer, f, p['robot_frame'])
            if pu_ is None or pu_ < math.radians(5.0):
                break
            self.drive_straight(0.05, seg.speed, gh, 'CROSS:HSTEP_ON', 10.0, True)
            extra += 0.05
        if extra > 0.0:
            self.get_logger().info(f'H-Step: {extra:.2f} m more until level on the tile')
            seg = Segment(seg.gait, max(0.05, seg.distance - extra), seg.speed, seg.auto)
        r0 = self.robot(f)
        pu0 = lookup_nose_pitch(self.tf_buffer, f, p['robot_frame'])
        self.set_state(f'SWITCH_GAIT:{seg.gait}', gh)
        why = hold_watch(p['settle_time'])
        if why is not None:
            self.get_logger().warn(f'H-Step -> {seg.gait}: {why} during the settle: driving '
                                   'on in H-Step')
            self.hstep_ok = False
            return Segment('rug_h_step', seg.distance, seg.speed, seg.auto)
        self.send_code(self.config.gaits[seg.gait], seg.gait)
        self.current_gait = seg.gait
        why = hold_watch(p['gait_switch_wait'])
        if why is not None:
            self.get_logger().warn(f'H-Step -> {seg.gait}: {why} after the switch: driving on')
            self.hstep_ok = False
        else:
            self.get_logger().info(f'H-Step -> {seg.gait}: switched with all four feet up')
            self.hstep_ok = True
        return seg

    def on_junction_look(self, m):
        try:
            import json
            d = json.loads(m.data)
            self.junction_looks[int(d['id'])] = (time.monotonic(), [float(y) for y in d['yaws']])
        except Exception:
            pass

    def junction_look_around(self, o, gh):
        """caven 26 Nov: on a junction tile, look around instead of going straight off. Fully
        on the tile, switched to General: turn (turn_to: terrain_turn_max_deg steps, its tilt
        guard) to each heading the mission sent, stand 3.5 s (a /scene/look for the photo),
        then back to the crossing heading and on. Once per track, within 60 s of the note."""
        got = self.junction_looks.pop(o.id, None)
        if got is None or time.monotonic() - got[0] > 60.0:
            return
        if max(abs(self.tilt[0]), abs(self.tilt[1])) > math.radians(5.0):
            self.get_logger().info(f'junction look on {o.type} {o.id}: leaning 5+ deg, skipped')
            return
        r0 = self.robot(self.p['global_frame'])
        if r0 is None:
            return
        self.get_logger().info(f'junction look on {o.type} {o.id}: {len(got[1])} headings')
        pub = getattr(self, '_scene_look_pub', None)
        if pub is None:
            pub = self._scene_look_pub = self.create_publisher(String, '/scene/look', 10)
        try:
            for yaw in got[1]:
                self.set_state('CROSS:JUNCTION_LOOK', gh)
                if max(abs(self.tilt[0]), abs(self.tilt[1])) > math.radians(5.0):
                    self.get_logger().warn('junction look: leaning 5+ deg before a turn: stopped')
                    break
                self.turn_to(yaw, gh)
                if max(abs(self.tilt[0]), abs(self.tilt[1])) > math.radians(10.0):
                    self.get_logger().warn('junction look: leaning 10+ deg: stopped')
                    break
                import json
                pub.publish(String(data=json.dumps({'id': f'junction {o.id} {yaw:.2f}'})))
                self.hold(3.5, gh)
        except (Retryable, Aborted) as e:
            self.get_logger().warn(f'junction look: {e}: on with the crossing')
        finally:
            try:
                self.turn_to(r0[2], gh)
            except (Retryable, Aborted) as e:
                self.get_logger().warn(f'junction look: back to the crossing heading: {e}')

    def check_cancel(self, gh):
        if self.shutting_down or not rclpy.ok():
            raise Aborted('shutdown')
        if self.override.engaged:
            raise Overridden()
        if gh is not None and gh.is_cancel_requested:
            raise Aborted('cancelled')

    # ---------------------------------------------------------------- AI gait (stairs only)
    def enter_ai(self, gh):
        """Stand still, send Enter AI, stand still ai_enter_wait. Only STAIRS calls this, after
        its label checks; the caller must make sure exit_ai() runs (try/finally)."""
        self.set_state('STAIRS:AI_ENTER', gh)
        self.hold(0.5, gh)
        with self.ai_lock:
            self.in_ai = True           # before sending: an error after this still exits
            self.ai_leaving = False
            self.send_code(cmds.AI_ENTER, 'enter AI')
        self.current_gait = None        # gait codes don't apply in AI
        self.hold(self.p['ai_enter_wait'], gh)

    def set_ai_guard(self, max_m, max_s):
        """STAIRS says how far (m from the current odom pose) and how long AI may last."""
        p = self.robot(self.p['odom_frame'])
        self.ai_guard = {'xy': None if p is None else (p[0], p[1]), 'max_m': float(max_m),
                         'max_s': float(max_s), 't0': time.monotonic()}

    def check_ai_guard(self):
        """Independent of STAIRS' own loop (5 Hz): AI entered by this node is forced off when
        no crossing is running any more, or the dog has gone further / longer than the guard
        allows (more than 1 cell past the stairs: AI points there don't count and it's unsafe).
        AI sent by someone else (ai_gait_test, an operator) is left alone."""
        g = self.ai_guard
        if not self.in_ai or g is None or self.ai_leaving:
            return
        why = None
        if not self.busy.locked():
            why = 'no crossing running'
        elif time.monotonic() - g['t0'] > g['max_s'] + 3.0:
            why = f'in AI longer than {g["max_s"]:.0f} s'
        elif g['xy'] is not None:
            p = self.robot(self.p['odom_frame'])
            if p is not None and math.hypot(p[0] - g['xy'][0], p[1] - g['xy'][1]) \
                    > g['max_m'] + 0.15:
                why = f'more than {g["max_m"]:.2f} m from where AI began (> 1 cell past the stairs)'
        if why:
            self.get_logger().error(f'AI guard: {why}: forcing AI off')
            self.exit_ai(f'guard: {why}')

    def exit_ai(self, reason=''):
        """Leave AI: stop, Exit AI, wait, auto mode. Safe to call any time and more than once
        (does nothing unless in AI). Never raises and ignores cancel / override / shutdown, so it
        runs on every way out: done, retry, abort, timeout, Ctrl-C, node shutdown."""
        with self.ai_lock:
            if not self.in_ai:
                return True
            self.ai_leaving = True      # STAIRS stops sending speed at once
            log = self.get_logger()
            log.warn('leaving AI gait' + (f' ({reason})' if reason else ''))
            period = 1.0 / self.p['cmd_rate']

            def still(seconds):
                end = time.monotonic() + seconds
                while time.monotonic() < end:
                    try:
                        t = Twist()       # straight to the publisher: even under override
                        self.cmd_pub.publish(t)
                    except Exception:
                        return
                    time.sleep(period)
            still(0.5)
            ok = False
            for code, label in ((cmds.AI_EXIT, 'exit AI'), (cmds.AUTO_MODE, 'auto mode')):
                try:
                    log.info(f'/simple_cmd {label} ({hex(code)})'
                             + (' [dry run, not sent]' if self.p['dry_run'] else ''))
                    if not self.p['dry_run']:
                        # publish even without a matched subscriber: the topic is transient-
                        # local, so a driver that (re)joins still gets it as the last command
                        cmds.wait_for_subscriber(self.simple_pub, 2.0, log, self)
                        self.simple_pub.publish(cmds.simple_cmd(MotionSimpleCMD, code))
                    ok = ok or code == cmds.AI_EXIT
                except Exception as e:
                    log.error(f'could not send {label}: {e}')
                still(self.p['ai_exit_wait'] if code == cmds.AI_EXIT else 0.5)
            if ok:
                self.in_ai = False
                self.ai_guard = None
            else:
                log.error('Exit AI NOT sent: switch the dog back by hand (remote / lite3_manual)')
            self.current_gait = None    # unknown after AI: the next gait switch is really sent
            self.ai_leaving = not ok    # failed: keep STAIRS stopped
            return ok

    def hold(self, seconds, gh):
        """Publish zero velocity for `seconds`."""
        period = 1.0 / self.p['cmd_rate']
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.check_cancel(gh)
            self.send_vel()
            time.sleep(period)

    def robot(self, frame):
        return lookup_xyyaw(self.tf_buffer, frame, self.p['robot_frame'])

    def find_track(self, obstacle_id, type_name):
        if self.obstacles is None:
            return None
        if obstacle_id and not any(o.id == obstacle_id for o in self.obstacles.obstacles):
            return self.remembered(obstacle_id)
        robot = self.robot(self.p['global_frame'])
        best, best_d = None, None
        for o in self.obstacles.obstacles:
            if obstacle_id:
                if o.id == obstacle_id:
                    return self.as_asked(o)
                continue
            if not o.confirmed or o.crossed:
                continue
            if type_name:
                if o.type != type_name:
                    continue
            else:
                t = self.config.type_by_name(o.type)
                if t is None or not t.cross:
                    continue   # "unknown" is only crossed when asked for by name
            if robot is None:
                return o
            d = math.hypot(o.entry_pose.position.x - robot[0], o.entry_pose.position.y - robot[1])
            if best is None or d < best_d:
                best, best_d = o, d
        return best

    def track_by_id(self, obstacle_id):
        if self.obstacles is None:
            return None
        for o in self.obstacles.obstacles:
            if o.id == obstacle_id:
                return self.as_asked(o)
        return self.remembered(obstacle_id)

    def remembered(self, obstacle_id, max_age=240.0):
        """A track the detector has dropped, as last seen (within max_age s), or None. Asked
        for by id only; squaring up then switches to its re-detected track (fresh_neighbour)."""
        got = getattr(self, 'track_memory', {}).get(obstacle_id)
        if got is None or time.monotonic() - got[0] > max_age or got[1].crossed:
            return None
        return self.as_asked(got[1])

    def as_asked(self, o):
        """The track with the type the mission asked to cross it as, when that is the
        curtain: a curtain cell read as a terrain cell with a "wall foot" (the cloth) behind
        its edge was never tried as the curtain (540 r267 A, r258 F)."""
        want = getattr(self, 'type_override', {}).get(o.id)
        tile = getattr(self, 'tile_asked', {}).get(o.id)
        if want is None and tile is not None and o.type == 'stairs':
            # asked as a terrain tile, flipped to stairs mid-crossing: still the tile, in the
            # box step-up gait. E real_717c: the pipe tile asked as terrain_triangles turned
            # "stairs" at square-up, went on in H-Step and fell at its 20 cm edge
            want = tile
        if want is not None and o.type != want:
            o = copy.deepcopy(o)
            o.type = want
        if o.type != 'stairs' and want is None and (
                o.id in self.__dict__.get('stairs_retyped', ()) or self.tall_stairs_track(o)):
            # the stairs by STAIRS_CHECK / DEPTH_STAIRS, or 0.70 m+ tall with a 0.10-0.25 m first
            # step on a 0.6-1.0 m face (the mission's tall_stairs): the stairs for the whole
            # crossing, square-up included (real dog 26 Nov stairs2: triangles 1 refused blind
            # at square-up, "0.70 m+ tall ... the stairs" only 16 s after the hand-over)
            self.__dict__.setdefault('stairs_retyped', set()).add(o.id)
            o = copy.deepcopy(o)
            o.type = 'stairs'
        if o.type == 'curtain' and o.id in getattr(self, 'curtain_flip', ()):
            # (crossed from the side the dog is on: the yaw turned round about the cloth)
            o = copy.deepcopy(o)
            yaw_ = pose_xyyaw(o.entry_pose)[2] + math.pi
            o.entry_pose.orientation.x = 0.0
            o.entry_pose.orientation.y = 0.0
            o.entry_pose.orientation.z = math.sin(yaw_ / 2)
            o.entry_pose.orientation.w = math.cos(yaw_ / 2)
        o = self.curtain_on_cell_line(self.box_face_to_dog(self.square_to_grid(o)))
        nd = getattr(self, 'side_nudge', {}).get(getattr(o, 'id', None))
        if nd is not None and getattr(o, 'entry_pose', None) is not None:
            # moved off a side wall for this crossing (side_room_nudge): the same entry for
            # Nav2's retries and the square-up, not back beside the wall
            o = copy.deepcopy(o)
            o.entry_pose.position.x += nd[0]
            o.entry_pose.position.y += nd[1]
        return o

    @staticmethod
    def tall_stairs_track(o):
        """mission_runner.tall_stairs: a tile-like or untyped track 0.70 m+ tall (LITE3_TALL_STAIRS_H)
        to RAIL_MAX, first step 0.10-0.25 m, face 0.6-1.0 m."""
        import os
        from .obstacle_types import RAIL_MAX
        ty_ = str(getattr(o, 'type', ''))
        if not (ty_ in ('course_step', 'unknown', 'stairs?') or ty_.startswith('terrain')):
            return False
        h = float(getattr(o, 'max_height', 0.0) or 0.0)
        st = float(getattr(o, 'entry_step_height', 0.0) or 0.0)
        w = float(getattr(o, 'face_width', 0.0) or 0.0)
        th = float(os.environ.get('LITE3_TALL_STAIRS_H', '0.70'))
        sm = float(os.environ.get('LITE3_TALL_STAIRS_STEP_MIN', '0.12'))
        # (d 0.10+: a wall face, G tr1623 d 0.06-0.07, is no stairs)
        return th <= h <= RAIL_MAX and sm <= st <= 0.25 and 0.6 <= w <= 1.0 and \
            float(getattr(o, 'depth', 0.0) or 0.0) >= 0.10

    def tall_track(self, o):
        """The stairs, stairs-shaped, or a tile-like track 0.40 m+ tall: lined up from 0.9 m and
        STAIRS_CHECK'd before a blind refusal."""
        h = float(getattr(o, 'max_height', 0.0) or 0.0)
        ty_ = str(getattr(o, 'type', ''))
        # (0.55 m+, the stairs band: 0.40 backed off a 0.46 m terrain tile on the real dog)
        return ty_ == 'stairs' or self.stairs_shaped_step(o) or (h >= 0.55 and (
            ty_.startswith('terrain') or ty_ in ('course_step', 'unknown', 'stairs?')))

    def box_face_to_dog(self, o):
        """Under LITE3_BOX_TILES, with the course grid known: a terrain track in the cell next to
        the dog's (4-neighbour) is crossed through the edge the two cells share, at its middle,
        square to the grid, whatever face the detector fitted. On the real dog (box_1341-1358,
        22 Nov) the pipe tile in front of a square-on dog was tracked by a side face (yaw +81,
        face 0.60) and the pre-stage walk strafed sideways until stopped."""
        if not BOX_TILES or o is None or self.grid is None or \
                not str(o.type).startswith('terrain'):
            return o
        r = self.robot(self.p['global_frame'])
        if r is None:
            return o
        (sx, sy, syaw), (xmin, xmax, ymin, ymax), cell = self.grid
        if cell <= 0.0:
            return o
        co, si = math.cos(syaw), math.sin(syaw)

        def ij(x, y):
            u, v = co * (x - sx) + si * (y - sy), -si * (x - sx) + co * (y - sy)
            return int(math.floor((u - xmin) / cell)), int(math.floor((v - ymin) / cell))

        x, y, yaw = pose_xyyaw(o.entry_pose)
        t = ij(x + 0.15 * math.cos(yaw), y + 0.15 * math.sin(yaw))
        d = ij(r[0], r[1])
        di, dj = t[0] - d[0], t[1] - d[1]
        if abs(di) + abs(dj) != 1:
            return o
        # the shared edge's middle, in the grid frame, then the map
        u = xmin + (d[0] + 0.5 + 0.5 * di) * cell
        v = ymin + (d[1] + 0.5 + 0.5 * dj) * cell
        ex, ey = sx + co * u - si * v, sy + si * u + co * v
        nyaw = syaw + math.atan2(dj, di)
        if math.hypot(ex - x, ey - y) < 0.15 and abs(wrap_angle(nyaw - yaw)) < math.radians(10):
            return o
        # (throttled: the real dog logged it ~20x a second through SQUARE_UP, 24 Nov box_0811)
        self.get_logger().info(f'{o.type} {o.id}: crossed through the edge facing the dog, '
                               f'({ex:.2f},{ey:.2f}) yaw {math.degrees(nyaw):.0f} (tracked '
                               f'({x:.2f},{y:.2f}) yaw {math.degrees(yaw):.0f})',
                               throttle_duration_sec=5.0)
        o = copy.deepcopy(o)
        o.entry_pose.position.x, o.entry_pose.position.y = ex, ey
        o.entry_pose.orientation.x = o.entry_pose.orientation.y = 0.0
        o.entry_pose.orientation.z = math.sin(nyaw / 2)
        o.entry_pose.orientation.w = math.cos(nyaw / 2)
        return o

    def side_room_nudge(self, o, standoff, want=0.32, cap=0.25):
        """The pre-stage pose with a wall under `want` m off one flank on the SLAM map, and
        room on the other: o's entry moved sideways (at most `cap`) so both flanks have room,
        or the middle between them. Goals 0.08-0.23 m from a side wall sit in the costmap's
        lethal band: B real_703r10, 24 "Nav2 could not reach the pre-stage pose" aborts in a
        row (curtain 11 at (0.94,2.55) wall 0.08 m, curtain 20 wall 0.15-0.23)."""
        if self.map is None or o is None or getattr(o, 'entry_pose', None) is None or \
                o.id in getattr(self, 'side_nudge', {}):
            return o
        if o.type != 'curtain':
            # the curtain only (its line-up spot is in a corridor): a tile's entry is put on its
            # cell's middle line on purpose, and the tile's own rim reads as the "wall". E tr245
            # t1: triangles 9 "0.08 m off a wall on the left", entry moved 0.16 m right off the
            # cell line, the crossing hit the outer wall at (1.67,0.29) and the run ended there
            return o
        g = Grid.from_msg(self.map)
        x, y, yaw = pose_xyyaw(o.entry_pose)
        sx, sy = x - standoff * math.cos(yaw), y - standoff * math.sin(yaw)
        side = {}
        for k in (1, -1):
            a = yaw + k * math.pi / 2
            side[k] = min(free_distance(g, px, py, a, skip=0.0, max_range=1.0, half_width=0.05)
                          for px, py in ((sx, sy), (x - 0.05 * math.cos(yaw),
                                                    y - 0.05 * math.sin(yaw))))
        left, right = side[1], side[-1]
        if min(left, right) >= want or left + right < 2 * 0.22:
            return o
        if left + right >= 2 * want:
            shift = (want - left) if left < want else -(want - right)
        else:
            shift = (right - left) / 2      # the middle: as much room both sides as there is
        shift = max(-cap, min(cap, shift))
        if abs(shift) < 0.03:
            return o
        # +shift: towards the right flank (away from a near left wall)
        nx, ny = x + shift * math.sin(yaw), y - shift * math.cos(yaw)
        self.get_logger().info(f'{o.type} {o.id}: pre-stage {left:.2f} m off a wall on the left, '
                               f'{right:.2f} m on the right: entry moved {abs(shift):.2f} m '
                               f'{"right" if shift > 0 else "left"} to ({nx:.2f},{ny:.2f})')
        self.__dict__.setdefault('side_nudge', {})[o.id] = (nx - x, ny - y)
        o = copy.deepcopy(o)
        o.entry_pose.position.x, o.entry_pose.position.y = nx, ny
        return o

    def on_written_off(self, msg):
        try:
            import json
            self.written_off = {int(v) for v in json.loads(msg.data)}
        except (ValueError, TypeError):
            pass

    def on_grid(self, msg):
        try:
            import json
            g = json.loads(msg.data)
            self.grid = (tuple(float(v) for v in g['start']),
                         tuple(float(v) for v in g['bounds']), float(g['cell']))
        except (ValueError, KeyError, TypeError):
            pass

    def curtain_on_cell_line(self, o):
        """A curtain track up to 0.4 m sideways of its cell row's middle line, moved onto it:
        the curtain hangs in the middle of its cell. 552 r439 H b: the real curtain at x 3.57
        tracked at x 3.3, the push hit the cell's edge ("did not give way"); every first-time
        crossing in r431-r437 I started on the column (notes/sim_worker/curtain_lineup_552.md)"""
        if o is None or self.grid is None or \
                not (o.type == 'curtain' or (BOX_TILES and o.type == 'stairs')):
            return o
        # (the stairs too under LITE3_BOX_TILES: ~0.8-0.96 m wide, they fill their cell)
        (sx, sy, syaw), (xmin, xmax, ymin, ymax), cell = self.grid
        if cell <= 0.0:
            return o
        x, y, yaw = pose_xyyaw(o.entry_pose)
        co, si = math.cos(syaw), math.sin(syaw)
        u, v = co * (x - sx) + si * (y - sy), -si * (x - sx) + co * (y - sy)
        if abs(math.cos(yaw - syaw)) > 0.7:     # crossed along u: the middle line fixes v
            j = math.floor((v - ymin) / cell)
            nv = ymin + (j + 0.5) * cell
            nu = u
        else:
            i = math.floor((u - xmin) / cell)
            nu = xmin + (i + 0.5) * cell
            nv = v
        if math.hypot(nu - u, nv - v) >= 0.4 or (nu - u, nv - v) == (0.0, 0.0):
            return o
        o = copy.deepcopy(o)
        o.entry_pose.position.x = sx + co * nu - si * nv
        o.entry_pose.position.y = sy + si * nu + co * nv
        return o

    def square_to_grid(self, o):
        """A terrain track 15-40 deg off the course grid crossed along the grid instead,
        about its entry: the cells sit square on the grid (the map's axes are the start
        heading's). 550's blocks east of the start read as yaw -22 to -37 from the corner,
        "its far side is outside the course", two 60 s timeouts and two 47-70 s crossings in
        r421-r425 (notes/sim_worker/start_step_550.md); tracks at yaw 2-10 went fine."""
        if o.type == 'unknown' or getattr(o, 'entry_pose', None) is None:
            return o
        snap = BOX_TILES and o.type in ('stairs', 'curtain')
        if o.type in ('stairs', 'curtain') and not snap:
            return o
        yaw = pose_xyyaw(o.entry_pose)[2]
        # the grid's axes (the start heading's) when the mission sent them, else the map's
        a0 = self.grid[0][2] if getattr(self, 'grid', None) is not None else 0.0
        ax = a0 + round((yaw - a0) / (math.pi / 2)) * (math.pi / 2)
        off = abs(math.atan2(math.sin(yaw - ax), math.cos(yaw - ax)))
        if snap and o.type == 'stairs' and getattr(self, 'map', None) is not None:
            # the grid's axes where the stairs are, from the walls on the map round them: the
            # SLAM map turns a few degrees over a run, and a stairs line-up square to the start
            # heading's axes ran 5-11 deg off the real flight into its rail or the row wall (E
            # tr299 t2: "square to the grid, yaw 180 (tracked 172)", body collision 0.27 m off
            # the flight's centre line; G tr296 t1 approach yaw -11, I tr244 t2)
            ex_, ey_, _ = pose_xyyaw(o.entry_pose)
            a_loc = local_wall_axis(Grid.from_msg(self.map), ex_, ey_, a0)
            if a_loc is not None:
                self.get_logger().info(f'{o.type} {o.id}: the walls round it run '
                                       f'{math.degrees(wrap_angle(a_loc - a0)):+.0f} deg off '
                                       'the start axes: squaring to them',
                                       throttle_duration_sec=5.0)
                a0 = a_loc
                ax = a0 + round((yaw - a0) / (math.pi / 2)) * (math.pi / 2)
                off = abs(math.atan2(math.sin(yaw - ax), math.cos(yaw - ax)))
        if snap:
            # under LITE3_BOX_TILES the stairs and the curtain are crossed square to the grid
            # too, whatever yaw the track fitted: every face on the real course is on a cell
            # edge, and an off-axis line-up put the pre-stage pose in a corner ("Nav2 could not
            # reach the pre-stage pose" 4-11 times a run, 3x5_real set 3 on 0ff2f7b)
            if off < math.radians(3):
                return o
            self.get_logger().info(f'{o.type} {o.id}: crossed square to the grid, yaw '
                                   f'{math.degrees(ax):.0f} (tracked {math.degrees(yaw):.0f})',
                                   throttle_duration_sec=5.0)
        elif off < math.radians(15) or off > math.radians(40):
            return o
        # turned about its entry, which stays put, and the depth what the track covers along
        # the axis: turned about the middle, 550's 1.6-2.0 m merged block tracks put the entry,
        # and the pre-stage 0.85 m before it, at or past the start cell's back wall (r428 I:
        # every crossing "Nav2 could not reach the pre-stage pose" within 4 s, the dog in the
        # start cell all run)
        o = copy.deepcopy(o)
        if not snap:
            o.depth = float(o.depth) * math.cos(off)
        o.entry_pose.orientation.x = 0.0
        o.entry_pose.orientation.y = 0.0
        o.entry_pose.orientation.z = math.sin(ax / 2)
        o.entry_pose.orientation.w = math.cos(ax / 2)
        return o

    def is_fresh(self, o):
        age = (self.get_clock().now() - Time.from_msg(o.last_seen)).nanoseconds * 1e-9
        return age < self.p['track_fresh_time']

    def fresh_neighbour(self, o):
        best, best_d = None, None
        ox, oy, oyaw = pose_xyyaw(o.entry_pose)
        for t in (self.obstacles.obstacles if self.obstacles else []):
            if t.id == o.id or t.crossed or not self.is_fresh(t):
                continue
            if t.type not in (o.type, 'unknown'):
                continue
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            d = math.hypot(tx - ox, ty - oy)
            if d < self.p['retarget_dist'] and abs(wrap_angle(tyaw - oyaw)) < math.radians(50):
                if best is None or d < best_d:
                    best, best_d = t, d
        return best

    def track_on_line(self, o, x, y, heading, d, margin=0.05, any_type=False):
        """Another confirmed track (not o, but crossed ones too) under the line from (x, y), d m
        along heading, or under its end padded by half the dog's length, else None."""
        if self.obstacles is None:
            return None
        c, s = math.cos(heading), math.sin(heading)
        n = max(1, int((d + self.config.robot_length / 2) / 0.1))
        pts = [(x + c * k * 0.1, y + s * k * 0.1) for k in range(n + 1)]
        for t in self.obstacles.obstacles:
            # cells with ledges or gaps only: low terrain cells under the line are fine and
            # refusing them kept round 50 seed 502 from a curtain it crossed in rounds 47, 49
            if t.id == o.id:
                continue
            if o.type == 'stairs' and int(getattr(t, 'observations', 99)) < 20:
                # a thin track on the stairs' own approach, within 1 m in front of their
                # entry and on their axis: their riser or rails seen at a slant, not a tile.
                # D tr194 t2: "the line runs over terrain_triangles 16" (x7) 0.67 m in front
                # of the trial-2 stairs, x6 refusals
                ex_, ey_, eyaw_ = pose_xyyaw(o.entry_pose)
                tx_, ty_, _ = pose_xyyaw(t.entry_pose)
                ce_, se_ = math.cos(eyaw_), math.sin(eyaw_)
                al_ = ce_ * (tx_ - ex_) + se_ * (ty_ - ey_)
                lt_ = -se_ * (tx_ - ex_) + ce_ * (ty_ - ey_)
                if -1.0 <= al_ <= 0.1 and abs(lt_) < 0.4:
                    continue
            if any_type:
                # (every track but a curtain, confirmed or not: a box tile or the stairs typed
                # anything, under BOX_TILES)
                if t.type == 'curtain':
                    continue
                if t.type == 'unknown' and float(t.depth) <= 0.12 and \
                        float(getattr(t, 'max_height', 0.0)) < 0.40:
                    continue    # a thin, low unknown: a wall's foot or board, not a tile
            elif not t.confirmed or t.type not in LEDGE_TYPES:
                continue
            if t.type != 'stairs' and not t.crossed:
                share_ = float(getattr(t, 'type_share', 0.0) or 0.0)
                weak_ = t.type == 'unknown' or 0.0 < share_ < 0.5
                wide_ = max(float(t.face_width), float(t.depth)) > 1.3
                failed_ = self.__dict__.get('prestage_fail_n', {}).get(o.id, 0) >= 1
                # (or two cells wide and under 70% one type: G tr1658 t1, triangles 15 w 2.23,
                # 14 of 25 votes, refused stairs 2's direct approach 8 times)
                very_wide_ = max(float(t.face_width), float(t.depth)) > 1.6 and \
                    (share_ == 0.0 or share_ < 0.7)
                if (weak_ and (wide_ or failed_)) or very_wide_:
                    # a weakly typed track wider than a tile, or any weak one once a pre-stage
                    # failed: a phantom, not a ledge on the line. P tr2101: triangles w 2.0-2.2
                    # (mostly 'unknown' votes) in (1,0) and a w 1.1 one in (2,1) vetoed every
                    # stairs line-up
                    continue
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            ct, st = math.cos(tyaw), math.sin(tyaw)
            ty_ = self.config.type_by_name(t.type)
            depth = ty_.extent(t.depth) if ty_ is not None else t.depth
            for px, py in pts:
                a = ct * (px - tx) + st * (py - ty)
                b = -st * (px - tx) + ct * (py - ty)
                if -margin < a < depth + margin and abs(b) < t.face_width / 2 + margin:
                    return t
        return None

    def staging_pose(self, o, standoff):
        x, y, yaw = pose_xyyaw(o.entry_pose)
        return x - standoff * math.cos(yaw), y - standoff * math.sin(yaw), yaw

    def standing_on(self, robot):
        """A confirmed, uncrossed-or-crossed terrain cell or stairs track whose footprint the
        dog's centre is on (half a body length of margin in front), else None."""
        if self.obstacles is None or robot is None:
            return None
        for t in self.obstacles.obstacles:
            if not t.confirmed or not (t.type.startswith('terrain') or t.type == 'stairs'):
                continue
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            ct, st = math.cos(tyaw), math.sin(tyaw)
            ty_ = self.config.type_by_name(t.type)
            depth = ty_.extent(t.depth) if ty_ is not None else t.depth
            a = ct * (robot[0] - tx) + st * (robot[1] - ty)
            b = -st * (robot[0] - tx) + ct * (robot[1] - ty)
            if -self.config.robot_length / 2 < a < depth and abs(b) < t.face_width / 2:
                return t
        return None

    def turn_to(self, yaw, gh, speed=0.4, tol=math.radians(4)):
        """Turn on the spot to a map heading, the short way. On a terrain cell or the stairs,
        in steps of terrain_turn_max_deg with terrain_turn_pause stands between."""
        step = math.radians(self.p['terrain_turn_max_deg'])
        r = self.robot(self.p['global_frame'])
        t = self.standing_on(r) if r is not None else None
        boxed = BOX_TILES and t is None and self.on_box()
        if BOX_TILES and (t is not None or boxed) and \
                max(abs(self.tilt[0]), abs(self.tilt[1])) > math.radians(10.0) and \
                r is not None and abs(wrap_angle(yaw - r[2])) > tol:
            # leaning 10+ deg on a tile or box edge: no turn at all (the mission's rule too).
            # B tr38 t1: "0.90 m in front of it but 131 deg off: turning on the spot" by the
            # blocks box, fell at 38 deg
            self.get_logger().warn(f'leaning 10+ deg on a tile: not turning '
                                   f'{math.degrees(wrap_angle(yaw - r[2])):.0f} deg here')
            return
        if boxed:
            # raised or tilted on a box with no track under it: the same stepped turn
            t = SimpleNamespace(type='box tile', id='?')
        if t is not None and abs(wrap_angle(yaw - r[2])) > step + tol:
            sg0 = 1.0 if wrap_angle(yaw - r[2]) >= 0 else -1.0
            if any(math.hypot(r[0] - bx, r[1] - by) < 0.15 and sg0 == bs
                   for bx, by, bs in getattr(self, 'turn_blocked', [])):
                # this way round went nowhere from here before: refused before moving. C tr351
                # t1: "turn on the spot on terrain_triangles 8" at (1.48,0.37), a hit at each
                # new attempt's first step, 6 collisions
                self.get_logger().warn(f'turn on the spot on {t.type} {t.id}: this way round '
                                       'was blocked from here before: not turning')
                return
            self.get_logger().info(f'turn on the spot on {t.type} {t.id}: '
                                   f'{math.degrees(wrap_angle(yaw - r[2])):.0f} deg in '
                                   f'{self.p["terrain_turn_max_deg"]:.0f} deg steps')
            for _ in range(12):
                r = self.robot(self.p['global_frame'])
                if r is None:
                    break
                err = wrap_angle(yaw - r[2])
                if abs(err) <= step + tol:
                    break
                self._turn_to(wrap_angle(r[2] + math.copysign(step, err)), gh, speed, tol)
                self.send_vel()
                end = time.monotonic() + self.p['terrain_turn_pause']
                while time.monotonic() < end:
                    self.check_cancel(gh)
                    time.sleep(0.05)
                r2 = self.robot(self.p['global_frame'])
                if r2 is not None and abs(wrap_angle(r2[2] - r[2])) < 0.5 * step:
                    self.turn_blocked = getattr(self, 'turn_blocked', []) + \
                        [(r[0], r[1], 1.0 if err >= 0 else -1.0)]
                    # a step that went under half: against something the map doesn't show.
                    # Not on into it (F tr328 t1: "-89 deg in 30 deg steps" on the triangles
                    # at (1.66,0.41), a collision, after 5 more from the mission's turns there)
                    self.get_logger().warn(
                        f'turn on the spot on {t.type} {t.id}: a '
                        f'{math.degrees(step):.0f} deg step went '
                        f'{math.degrees(wrap_angle(r2[2] - r[2])):.0f} deg: against something, '
                        'stopping the turn')
                    return
        self._turn_to(yaw, gh, speed, tol)

    def _turn_to(self, yaw, gh, speed=0.4, tol=math.radians(4)):
        period = 1.0 / self.p['cmd_rate']
        end = time.monotonic() + 20.0
        # not turning (a foot against a wall): step away and try again, then give up. 548 r233
        # E sent angular z -0.4 for 60 s against the start cell's wall, yaw unchanged. Back
        # first, then forward, then to either side: in 540's start corner (lite, no Nav2
        # sidesteps) the back step alone left the turn blocked in 10 of 22 runs (L1-L3, J), and
        # the run was lost there every time
        mark_t, mark_yaw = time.monotonic(), None
        escapes = [(-0.1, 0.0, 'back'), (0.1, 0.0, 'forward'), (0.0, 0.1, 'left'),
                   (0.0, -0.1, 'right')]
        while time.monotonic() < end:
            self.check_cancel(gh)
            r = self.robot(self.p['global_frame'])
            if r is None:
                time.sleep(period)
                continue
            err = wrap_angle(yaw - r[2])
            if abs(err) < tol:
                break
            if mark_yaw is None:
                mark_yaw = r[2]
            elif time.monotonic() - mark_t > 4.0:
                if abs(wrap_angle(r[2] - mark_yaw)) < math.radians(3):
                    if not escapes:
                        self.get_logger().warn('turn on the spot: not turning; giving up the turn')
                        break
                    if BOX_TILES and (self.standing_on(r) is not None or self.on_box()):
                        # on a tile or a box edge: no blind 0.12 m steps (caven 22 Nov: no
                        # back-off or side step near a step edge). The real dog stepped about
                        # on the triangles and was overridden (24 Nov, launch -175759)
                        self.get_logger().warn('turn on the spot: not turning on a tile; giving '
                                               'up the turn, no escape steps here')
                        break
                    vx, vy, way = escapes.pop(0)
                    self.get_logger().warn('turn on the spot: not turning (against something?); '
                                           f'stepping {way} 0.12 m')
                    t_b = time.monotonic() + 1.2
                    while time.monotonic() < t_b:
                        self.check_cancel(gh)
                        self.send_vel(vx, vy, 0.0)
                        time.sleep(period)
                    self.send_vel()
                    # time to try the turn again after each step: the 20 s ran out after the
                    # back and forward steps and the sideways ones never came (558 r572 B)
                    end = max(end, time.monotonic() + 6.0)
                mark_t, mark_yaw = time.monotonic(), None
                continue
            self.send_vel(0.0, 0.0, math.copysign(max(0.15, min(speed, 1.2 * abs(err))), err))
            time.sleep(period)
        self.send_vel()

    def fitted_standoff(self, o):
        """_fitted_standoff, and for the stairs nearer in while the line-up spot lies on another
        cell's track: Nav2 treats terrain cells as walls, and 546's stairs (yaw 90, a ramp cell
        in front) had their line-up spot on the ramp, "Nav2 could not reach the pre-stage pose"
        twice and given up (r365 I, r368 D), with the platform cell's flat floor between."""
        st = self._fitted_standoff(o)
        if o.type != 'stairs' or self.obstacles is None:
            return st
        least = self.p['cross_standoff'] + 0.10
        s0 = st
        while True:
            px, py, _ = self.staging_pose(o, st)
            if self.terrain_at(o, px, py) is None:
                break
            if st <= least + 1e-3:
                return s0           # on the cell all the way in: no better spot
            st = max(least, st - 0.05)
        if st < s0 - 0.01:
            self.get_logger().info(f'line-up spot {s0:.2f} m out is on a terrain cell: lining '
                                   f'up {st:.2f} m out')
        return st

    def terrain_at(self, o, x, y, margin=0.1):
        """A confirmed terrain track (not o, not the curtain or "unknown") whose footprint
        holds (x, y), else None."""
        for t in self.obstacles.obstacles:
            if t.id == o.id or not t.confirmed or t.type in ('stairs', 'curtain', 'unknown',
                                                              'blocked'):
                continue
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            ct, st_ = math.cos(tyaw), math.sin(tyaw)
            ty_ = self.config.type_by_name(t.type)
            depth = ty_.extent(t.depth) if ty_ is not None else t.depth
            a = ct * (x - tx) + st_ * (y - ty)
            b = -st_ * (x - tx) + ct * (y - ty)
            if -margin < a < depth + margin and abs(b) < t.face_width / 2 + margin:
                return t
        return None

    def _fitted_standoff(self, o):
        """nav_standoff, or less when the wall behind the line-up spot is nearer than the dog's
        length (1.0 m cells entered round a corner)."""
        want = self.p['nav_standoff']
        t = self.config.type_by_name(o.type)
        if t is not None and t.push_through:
            # the cloth hangs mid-cell: 0.85 m out is the cell before, often terrain, and the
            # line-up there timed out every round on some seeds (4x5 rounds 22-25, seed 303).
            # It is pushed through from wherever the dog stands, so line up close
            want = min(want, self.p['cross_standoff'] + 0.10)
        if self.map is None:
            return want
        x, y, yaw = pose_xyyaw(o.entry_pose)
        g = Grid.from_msg(self.map)
        least = self.p['cross_standoff'] + 0.10
        fit = fit_standoff(g, x, y, yaw, want, least, self.config.robot_length)
        if fit is None and t is not None and t.push_through:
            # a curtain on a cell edge with the outer wall a cell behind: no room for the usual
            # line-up, and "None" fell back to the full standoff, the pre-stage pose in the
            # wall (B real_717r2: curtain 3/6 pre-stage (0.03-0.40,2.55), "nearest wall 0.00
            # m", 4 Nav2 aborts, never crossed). It is pushed through from wherever the dog
            # stands: as far out as the tail allows, 0.2 m at least
            fit = fit_standoff(g, x, y, yaw, want, 0.2, self.config.robot_length)
        # a curtain hangs mid-cell: 0.5 m of flat floor in front of it, so line up on that
        # rather than on the cell behind (round 57: "line-up spot not free floor")
        rb = self.robot(self.p['global_frame'])
        free = free_standoff(g, x, y, yaw, fit or want,
                             0.25 if t is not None and t.push_through else least,
                             near=rb[:2] if rb is not None else None)
        if free is not None and free < (fit or want) - 0.01:
            # the spot that far out is in the next cell (terrain, a wall): line up nearer in
            self.get_logger().info(f'line-up spot {fit or want:.2f} m out is not seen floor: '
                                   f'lining up {free:.2f} m out')
            return free
        if fit is None:
            return want
        if fit < want - 0.01:
            self.get_logger().info(f'wall {fit + self.config.robot_length / 2 + 0.05:.2f} m '
                                   f'behind the line-up spot: lining up {fit:.2f} m out')
        return fit

    def unseen_on_line(self, x, y, heading, d):
        """How many 10 cm steps along the line from (x, y) are unknown on the SLAM map."""
        g = Grid.from_msg(self.map)
        unseen = 0
        for k in range(1, int(d / 0.1) + 1):
            i, j = g.cell(x + k * 0.1 * math.cos(heading), y + k * 0.1 * math.sin(heading))
            if not (0 <= i < g.data.shape[0] and 0 <= j < g.data.shape[1]) or g.data[i, j] < 0:
                unseen += 1
        return unseen

    def direct_approach(self, o, gh, standoff=None):
        """Nav2 can't get to the pre-stage pose (inflation in a tight cell): drive there
        ourselves when it is close and the straight line is clear of walls on the SLAM map.
        Square-up turns the dog onto the obstacle afterwards. The cell was dropped and the rest of
        the course left behind it (Gazebo batch F, seeds 6000 and 6003)."""
        robot = self.robot(self.p['global_frame'])
        if robot is None or self.map is None:
            return False
        if self.direct_failed_here(o.id, robot):
            return False
        sx, sy, _ = self.staging_pose(o, standoff or self.p['nav_standoff'])
        d = math.hypot(sx - robot[0], sy - robot[1])
        if d > self.p['direct_max']:
            return False
        if d < 0.05:
            return True
        heading = math.atan2(sy - robot[1], sx - robot[0])
        free = free_distance(Grid.from_msg(self.map), robot[0], robot[1], heading, skip=0.3,
                             max_range=d + 0.6, half_width=0.2)
        half = self.config.robot_length / 2
        st = standoff or self.p['nav_standoff']
        self.standoff = st
        _, _, oyaw = self.staging_pose(o, 0.0)
        if free < d + half and abs(math.cos(heading - oyaw)) > 0.9 and \
                math.cos(heading - oyaw) < 0:
            # the spot is straight back from the face and the wall behind is nearer: line up
            # as far back as fits (3x6 seed 104: a spot 0.41 m back with 0.40 m free, in the
            # start cell; Nav2 and the direct drive both gave up and so did the run)
            short = d + half + 0.05 - free
            if st - short >= self.p['cross_standoff']:
                self.standoff = st - short
                sx, sy, _ = self.staging_pose(o, self.standoff)
                d = math.hypot(sx - robot[0], sy - robot[1])
                self.get_logger().info(f'wall behind: lining up {self.standoff:.2f} m out')
                if d < 0.15:
                    return True     # square-up covers the last few cm
                free = d + half + 0.05
        # 10 cm of the nose may overlap what the SLAM map marks: its cells are inflated by the
        # map's resolution and the stairs' first riser read 1.0 m ahead of a spot 0.8 m away
        # (4x6 round 32 seed 403, refused until the clock ran out)
        if free < d + half - 0.10:
            self.get_logger().info(f'no direct way to the pre-stage pose either (wall {free:.2f} m '
                                   f'ahead, {d:.2f} m to go)')
            return False
        # only over floor SLAM has seen: a straight drive to a spot on unseen floor went off a
        # 50 cm edge (4x6 round 42 seed 406, the first 4x6 fall)
        unseen = self.unseen_on_line(robot[0], robot[1], heading, d)
        if unseen > 1:
            self.get_logger().info(f'no direct way to the pre-stage pose: {unseen * 0.1:.1f} m of '
                                   'the line is unseen floor')
            return False
        # not over another cell: a straight drive sideways across the triangles to the
        # curtain's line-up spot dropped a foot off its 20 cm ledge (4x6b rounds 46 and 49,
        # seed 506, the same spot both times)
        # (under LITE3_BOX_TILES every tile type, the body's width either side: C tr348 t1
        # drove 0.37 m straight onto terrain_cell 15 beside the line, not a ledge type, tilt 12,
        # stuck there from 292 s to the end)
        on = self.track_on_line(o, robot[0], robot[1], heading, d,
                                margin=0.20 if BOX_TILES else 0.05, any_type=BOX_TILES)
        if on is not None:
            self.get_logger().info(f'no direct way to the pre-stage pose: the line runs over '
                                   f'{on.type} {on.id}')
            return False
        ts_ = self.tilted_on_line(robot[0], robot[1], heading, d) if BOX_TILES else None
        if ts_ is not None:
            self.get_logger().info(f'no direct way to the pre-stage pose: the line runs over '
                                   f'({ts_[0]:.2f},{ts_[1]:.2f}), where the body was tilted '
                                   '8+ deg (an untracked tile)')
            return False
        # behind the dog: back up to it rather than turn round in a 1 m cell (3x6 seed 101: two
        # wall hits turning about 0.3 m in front of the curtain)
        back = math.cos(heading - robot[2]) < 0
        # a curtain's cell and the cell before the stairs are flat floor by the rules, and the
        # line is seen and off the other cells (checked above): backing to the line-up spot is
        # safe further. Refusing it left the curtain on three 25 s Nav2 tries, twice, every
        # round on seed 502 (4x6b r59-r63), and the stairs the same way (r64 seed 503, 0.71 m)
        t = self.config.type_by_name(o.type)
        back_max = 0.75 if o.type == 'stairs' or (t is not None and t.push_through) else 0.35
        if back and d > back_max:
            # on flat floor with room to turn all round: turn, walk to it facing forward, and
            # let square-up turn back onto the obstacle. Refusing left terrain cells on "too far
            # to back up blind" 2-3 times a run (4x6b round 89 seeds 507 and 508)
            g = Grid.from_msg(self.map)
            room = min(free_distance(g, robot[0], robot[1], robot[2] + k * math.pi / 6,
                                     skip=0.0, max_range=1.0, half_width=0.05)
                       for k in range(12))
            under = self.on_terrain()     # within a body length of o's own face counts
            if (under is None or under.id == o.id) and room >= half + 0.15 and \
                    self.unseen_on_line(robot[0], robot[1], heading, d) == 0:
                self.get_logger().info(f'pre-stage pose {d:.2f} m behind, {room:.2f} m of room '
                                       'all round on flat floor: turning to walk to it')
                back = False
        if back and d > back_max:
            # backing blind (no camera behind) put the dog on a tilted cell, and the turn
            # round to face the obstacle there was a fall (4x5 local seed 302: 0.69 m back)
            self.get_logger().info(f'pre-stage pose {d:.2f} m behind: too far to back up blind')
            return False
        # arriving side-on: square-up turns the dog there. Not where it has no room to turn:
        # it ended sideways against the wall by the stairs, hit it on the turn and stayed
        # stuck (4x6b round 90 seeds 501, 502 and 503; round 84 seed 506)
        if back and free < d + half + 0.05 and d <= 0.25:
            # nearly there: back up only what fits and line up from here. 549 L4 r568 J gave
            # up its stairs on "wall 0.53 m behind, 0.17 m to go", 0.04 m short of room
            d = max(0.0, free - half - 0.05)
            self.get_logger().info(f'pre-stage pose nearly reached: backing only {d:.2f} m '
                                   f'(wall {free:.2f} m behind)')
            if d < 0.05:
                return True
        if back and free < d + half + 0.05:
            # backing blind: none of the 10 cm overlap allowed going forward. A 0.15 m back-up
            # into the wall behind wedged the dog for the rest of the run, 5 hits (4x6c round
            # 101, the fixed course)
            self.get_logger().info(f'no blind back-up to the pre-stage pose: wall {free:.2f} m '
                                   f'behind, {d:.2f} m to go')
            return False
        arrive = heading + math.pi if back else heading
        if abs(wrap_angle(arrive - oyaw)) > math.radians(45.0):
            g = Grid.from_msg(self.map)
            room = min(free_distance(g, sx, sy, k * math.pi / 6, skip=0.0, max_range=1.0,
                                     half_width=0.05) for k in range(12))
            if room < half + 0.05 and self.crab_to_prestage(o, robot, sx, sy, oyaw, gh, half):
                return True
            if room < half + 0.05:
                self.get_logger().info(f'no direct drive to the pre-stage pose: it would arrive '
                                       f'{math.degrees(abs(wrap_angle(arrive - oyaw))):.0f} deg '
                                       f'off with {room:.2f} m of room to turn')
                return False
        if BOX_TILES and max(abs(self.tilt[0]), abs(self.tilt[1])) >= math.radians(18.0):
            # steeper than a ramp face, half over a box edge: no drive from here (as for any walk off a
            # box). A tr60 t1 drove 0.53 m to terrain_blocks 1's pre-stage at tilt 20.4 and
            # fell at 38 deg, "needs a person"
            self.get_logger().info('no direct drive to the pre-stage pose: tilted 18+ deg '
                                   'on a box edge')
            return False
        self.get_logger().warn(f'{"backing" if back else "driving"} the {d:.2f} m to the '
                               'pre-stage pose straight')
        self.set_state('DIRECT', gh)
        want = heading + math.pi if back else heading
        self.turn_to(want, gh)
        r2 = self.robot(self.p['global_frame'])
        if r2 is not None and abs(wrap_angle(want - r2[2])) > math.radians(20.0):
            # the turn was refused or fell short (leaning 10+ deg on a tile): a straight drive
            # now goes the wrong way. F tr358 t1 after stairs 15: "not turning -88 deg here",
            # then drove 0.43 m sideways into the wall, rolled 21 deg
            self.get_logger().info(f'no direct drive to the pre-stage pose: still '
                                   f'{math.degrees(abs(wrap_angle(want - r2[2]))):.0f} deg off '
                                   'after the turn')
            return False
        v = min(self.p['approach_speed'], self.box_prep(gh, 'direct drive') or 9.0)
        try:
            self.drive_straight(d, v, gh, 'DIRECT', d / v * 3 + 5, not back, reverse=back)
        except Retryable:
            self.direct_failed(o.id, robot)
            return False
        return True

    def crab_to_prestage(self, o, robot, sx, sy, oyaw, gh, half):
        """The pre-stage spot has no room to turn on, but the dog has room here: turn here to
        face the obstacle, then step sideways (and a little on or back) to the spot, arriving
        square with no turn there. 3x5_real A/D: the curtain on the start cell's edge, "would
        arrive 93 deg off with 0.35 m of room to turn", Nav2 failed, and in 5 of 6 A runs
        (real_712-717) the dog never left the start area. True if it got there."""
        if BOX_TILES and self.on_box():
            # no sideways step on a box tile or tilted at its edge (the mission's rule for
            # side steps too). B real_707e: "turning here to face triangles 8, then 0.57 m
            # sideways", fell at 33 deg
            self.get_logger().info('no sideways step to the pre-stage pose: on a box tile')
            return False
        g = Grid.from_msg(self.map)
        room_here = min(free_distance(g, robot[0], robot[1], robot[2] + k * math.pi / 6,
                                      skip=0.0, max_range=1.0, half_width=0.05)
                        for k in range(12))
        if room_here < half + 0.05:
            return False
        c, s = math.cos(oyaw), math.sin(oyaw)
        dx, dy = sx - robot[0], sy - robot[1]
        along, lat = c * dx + s * dy, -s * dx + c * dy
        if abs(along) > 0.5 or abs(lat) > 0.9 or along < -0.35:
            return False
        if abs(lat) >= 0.05:
            # the body swept sideways: clear on the map from nose to tail
            side = oyaw + math.copysign(math.pi / 2, lat)
            free = free_distance(g, robot[0], robot[1], side, skip=0.1,
                                 max_range=abs(lat) + 0.4, half_width=half)
            if free < abs(lat) + 0.22:
                self.get_logger().info(f'no sideways step to the pre-stage pose: wall {free:.2f} '
                                       f'm to the side, {abs(lat):.2f} m to go')
                return False
            swept = None
            if BOX_TILES:
                # the whole body sweeps sideways: nose, middle and tail lines, every track but
                # a curtain. B tr84 t2: "0.59 m sideways" to curtain 17's pre-stage beside the
                # stairs fell at 38 deg (the line check saw only confirmed ledge types)
                for k in (-1.0, 0.0, 1.0):
                    bx, by = robot[0] + k * half * c, robot[1] + k * half * s
                    swept = swept or self.track_on_line(o, bx, by, side, abs(lat), margin=0.15,
                                                        any_type=True)
            if self.unseen_on_line(robot[0], robot[1], side, abs(lat)) > 1 or \
                    swept is not None or \
                    self.track_on_line(o, robot[0], robot[1], side, abs(lat)) is not None:
                self.get_logger().info('no sideways step to the pre-stage pose: unseen floor or '
                                       'another cell on the way')
                return False
        self.get_logger().warn(f'pre-stage spot has no room to turn: turning here to face '
                               f'{o.type} {o.id}, then {abs(lat):.2f} m sideways and '
                               f'{along:+.2f} m on to it')
        self.set_state('DIRECT', gh)
        self.turn_to(oyaw, gh)
        v = min(0.10, self.box_prep(gh, 'sideways step') or 9.0)
        period = 1.0 / self.p['cmd_rate']
        t0 = time.monotonic()
        best, best_t = None, t0
        while True:
            self.check_cancel(gh)
            r = self.robot(self.p['global_frame'])
            if r is None:
                self.send_vel()
                return False
            ex, ey = sx - r[0], sy - r[1]
            ea, el = math.cos(r[2]) * ex + math.sin(r[2]) * ey, \
                -math.sin(r[2]) * ex + math.cos(r[2]) * ey
            err = math.hypot(ea, el)
            now = time.monotonic()
            if err < 0.05:
                self.send_vel()
                return True
            if best is None or err < best - 0.02:
                best, best_t = err, now
            if now - best_t > self.p['stall_time'] or now - t0 > 30.0:
                self.send_vel()
                self.get_logger().warn(f'sideways step to the pre-stage pose stalled '
                                       f'{err:.2f} m short')
                self.direct_failed(o.id, robot)
                return False
            k = v / max(err, v)
            self.send_vel(vx=ea * k if err > 0.15 else ea * v / 0.15,
                          vy=el * k if err > 0.15 else el * v / 0.15,
                          wz=max(-0.3, min(0.3, 1.5 * wrap_angle(oyaw - r[2]))))
            time.sleep(period)

    def direct_failed(self, oid, robot):
        self.__dict__.setdefault('direct_bad', {}).setdefault(oid, []).append(robot[:2])

    def direct_failed_here(self, oid, robot, r=0.4):
        """A straight drive or turn towards this obstacle already stalled from here: the SLAM
        map called the line clear and a wall was in it. 517's curtain: the same walk into the
        same wall twice per try, 4 collisions (4x6b_boards round 149)."""
        bad = getattr(self, 'direct_bad', {}).get(oid, [])
        if any(math.hypot(robot[0] - x, robot[1] - y) < r for x, y in bad):
            self.get_logger().info(f'no straight drive to {oid}: it stalled from here before')
            return True
        return False

    # ---------------------------------------------------------------- phases
    def navigate(self, target, gh):
        if not self.p['use_nav2']:
            return True
        if not self.nav.wait_for_server(timeout_sec=5.0):
            raise Aborted(f'Nav2 action {self.p["nav2_action"]} not available')
        goal = NavigateToPose.Goal()
        goal.pose = make_pose_stamped(self.p['global_frame'], self.get_clock().now().to_msg(),
                                      *target)
        recov = [0]

        def feedback(msg):
            recov[0] = getattr(msg.feedback, 'number_of_recoveries', 0)

        fut = self.nav.send_goal_async(goal, feedback_callback=feedback)
        start = time.monotonic()
        while not fut.done():
            self.check_cancel(gh)
            if time.monotonic() - start > 10.0:
                self.get_logger().warn('Nav2 did not answer the goal')
                return False
            time.sleep(0.05)
        handle = fut.result()
        if not handle.accepted:
            self.get_logger().warn('Nav2 rejected the goal')
            return False
        res_fut = handle.get_result_async()
        start = time.monotonic()
        near_since = None
        prog, prog_t = None, time.monotonic()
        while not res_fut.done():
            try:
                self.check_cancel(gh)
            except Aborted:
                handle.cancel_goal_async()
                raise
            # close enough for square-up: Nav2 sat 25 s within 5-20 cm of the spot, twice in
            # one run (4x6c round 99 seed 510), and the time ran out on the stairs
            r = self.robot(self.p['global_frame'])
            if r is not None:
                # no progress: 7 of one run's line-ups started with a full 25 s Nav2 timeout
                # with the dog standing still in front of a wall (4x6c round 105 seed 510)
                if prog is None or math.hypot(r[0] - prog[0], r[1] - prog[1]) > 0.05 or \
                        abs(wrap_angle(r[2] - prog[2])) > math.radians(5.0):
                    prog, prog_t = r, time.monotonic()
                elif time.monotonic() - prog_t > 8.0:
                    self.get_logger().warn('Nav2: no progress for 8 s, cancelling')
                    handle.cancel_goal_async()
                    self.hold(0.5, gh)
                    return False
            if r is not None and math.hypot(target[0] - r[0], target[1] - r[1]) < 0.15 and \
                    abs(wrap_angle(target[2] - r[2])) < math.radians(30.0):
                near_since = near_since or time.monotonic()
                if time.monotonic() - near_since > 3.0:
                    self.get_logger().info('Nav2 is within 15 cm of the spot: square-up '
                                           'takes it from here')
                    handle.cancel_goal_async()
                    self.hold(0.3, gh)
                    return True
            else:
                near_since = None
            if recov[0] >= 3:
                # no plan: Nav2 sat 25 s in recoveries, twice per crossing (4x6b round 51)
                self.get_logger().warn(f'Nav2: {recov[0]} recoveries, no way there; cancelling')
                handle.cancel_goal_async()
                self.hold(0.5, gh)
                return False
            if time.monotonic() - start > self.p['nav_timeout']:
                self.get_logger().warn(f'Nav2 timed out after {self.p["nav_timeout"]:.0f} s, '
                                       'cancelling')
                handle.cancel_goal_async()
                self.hold(0.5, gh)
                return False
            time.sleep(0.05)
        from action_msgs.msg import GoalStatus
        return res_fut.result().status == GoalStatus.STATUS_SUCCEEDED

    def track_settled(self, ref, target):
        """True if the staging pose has stayed within the settle limits of where it was when the
        hold started (the track is no longer moving under the dog)."""
        if ref is None:
            return False
        return (math.hypot(target[0] - ref[0], target[1] - ref[1]) < self.p['square_settle_dist']
                and abs(wrap_angle(target[2] - ref[2])) < math.radians(self.p['square_settle_yaw_deg']))

    def square_up(self, obstacle_id, gh):
        p = self.p
        period = 1.0 / p['cmd_rate']
        start = time.monotonic()
        inside_since, hold_target = None, None
        seen = blind = False
        lost_since = None
        self.square_blind = False
        tol_yaw = math.radians(p['square_tol_yaw_deg'])
        still_pose, still_since, moving = None, time.monotonic(), False
        prog_best, prog_t = None, time.monotonic()
        # a square-up that was blocked from this pose before (0.15 m, 15 deg): not again, for
        # any track. C tr313 t1: 13 collisions at (1.66,0.39), each the same "yaw +22 deg"
        # square-up for triangles 18 / terrain_cell 1 from the same spot, t68-t602
        g0 = self.robot(p['global_frame'])
        if g0 is not None:
            now_ = time.monotonic()
            curtain_ = getattr(self, 'cross_type', '') == 'curtain'
            for b in getattr(self, 'blocked_squares', []):
                if curtain_ and len(b) > 3 and now_ - b[3] > 90.0:
                    # the curtain (a must-do) gets another try after 90 s: G tr696 t2, one
                    # square-up "lost from view" at 63 s, then "blocked there before" from the
                    # same pre-stage pose at every later try, curtain never crossed, FAIL 5
                    continue
                if math.hypot(g0[0] - b[0], g0[1] - b[1]) < 0.15 and \
                        abs(wrap_angle(g0[2] - b[2])) < math.radians(15.0):
                    raise Retryable(f'square-up from ({g0[0]:.2f},{g0[1]:.2f}) was blocked '
                                    'there before: not again')
        cam_ = getattr(self, 'camera', None)
        if cam_ is not None:
            # the camera subscribed now, not at the check: real dog 26 Nov full6, CURTAIN_CHECK
            # "no camera image" at 388.8 s (a fresh subscription's first frame can take 2 s+)
            o_ = self.track_by_id(obstacle_id) if obstacle_id else None
            if o_ is None or str(o_.type).startswith('curtain') or \
                    float(getattr(o_, 'max_height', 0.0) or 0.0) >= 0.40:
                cam_.want()
        try:
            return self._square_up_loop(obstacle_id, gh, p, period, start, tol_yaw)
        except Retryable as e:
            if 'square-up blocked' in str(e) and g0 is not None:
                self.__dict__.setdefault('blocked_squares', []).append(
                    (g0[0], g0[1], g0[2], time.monotonic()))
            raise

    def _square_up_loop(self, obstacle_id, gh, p, period, start, tol_yaw):
        inside_since, hold_target = None, None
        seen = blind = False
        lost_since = None
        still_pose, still_since, moving = None, time.monotonic(), False
        prog_best, prog_t = None, time.monotonic()
        while True:
            self.check_cancel(gh)
            # turning and not moving at all: the tail or nose is against a wall. Waiting out the
            # timeout held the same pose for 17 s, every try (4x6b round 84 seed 506: the
            # stairs 0/4, a collision on each turn at their foot)
            now_pose = self.robot(p['odom_frame'])
            if now_pose is not None:
                if still_pose is None or math.hypot(now_pose[0] - still_pose[0],
                                                    now_pose[1] - still_pose[1]) > 0.01 or \
                        abs(wrap_angle(now_pose[2] - still_pose[2])) > math.radians(1.0):
                    still_pose, still_since = now_pose, time.monotonic()
                elif moving and time.monotonic() - still_since > 5.0:
                    self.send_vel()
                    raise Retryable('square-up blocked: not moving for 5 s')
            if time.monotonic() - start > p['square_timeout']:
                # close enough on a wide cell: a dog that can't side-step the last 15 cm (a
                # wall beside it in the start cell, a flickering blocks track) crosses from
                # there. 4x6 seed 406 timed out here every round and never left the start.
                # Not on the stairs, whose narrow top needs the line
                o = self.track_by_id(obstacle_id)
                robot = self.robot(p['global_frame'])
                if o is not None and robot is not None and o.type != 'stairs':
                    ex, ey, eyaw = to_robot_frame(robot, self.staging_pose(o, self.standoff))
                    # 6 deg, not 12: +10 deg over a 1.24 m crossing drifted 0.2 m into the
                    # side wall, 5 collisions (4x6b round 68 seed 507)
                    # (10 deg at a curtain: 0.94 m between its posts for a 0.37 m dog, 1.16 m
                    # across, and 0.20 m of drift there is still inside. D real_705 on 34a75cb:
                    # curtain 17 held at x -0.10 y -0.05 yaw +7.1 three tries, never crossed)
                    yaw_ok = 10.0 if o.type == 'curtain' else 6.0
                    if abs(ex) < 0.15 and abs(ey) < 0.2 and abs(eyaw) < math.radians(yaw_ok):
                        self.send_vel()
                        self.get_logger().warn(
                            f'square-up timed out {ey:+.2f} m to the side, '
                            f'{math.degrees(eyaw):+.0f} deg off: crossing from here')
                        return o
                raise Retryable('square-up timed out')
            if not seen and not blind and time.monotonic() - start > p['square_lost_timeout']:
                o = self.track_by_id(obstacle_id)
                if o is None or not o.confirmed:
                    raise Retryable('square-up: obstacle not in view from the pre-stage pose')
                if o.type != 'stairs' and o.type != 'curtain' and self.tall_track(o) and \
                        o.id not in self.__dict__.get('stairs_verdicts', {}):
                    # not in view from here and tall: ask DEPTH_STAIRS / STAIRS_CHECK before any
                    # blind refusal (real dog 26 Nov stairs2/3: the stairs as triangles 1, lost
                    # by the LiDAR 0.5 m out, "no blind approach to a tile", never checked)
                    self.send_vel()
                    self._stairs_probe = True
                    try:
                        self.stairs_check(o, gh)
                    finally:
                        self._stairs_probe = False
                    o = self.track_by_id(obstacle_id) or o
                    self.set_state('SQUARE_UP', gh)
                if o.type == 'stairs' and o.observations < 10 and \
                        o.id not in self.__dict__.get('stairs_retyped', ()):
                    # stairs typed on a handful of clouds and not in view now: not crossed blind
                    # in H-Step. E real_716r5: the pipe tile typed '26:stairs' on x5 {stairs 2,
                    # unknown 3}, squared up on its last-seen pose, fell at its 18 cm edge
                    raise Aborted(f'stairs {o.id} seen in only {o.observations} clouds and not in '
                                  'view from the pre-stage pose: not crossing it blind')
                refused_ = self.__dict__.setdefault('blind_refused', {})
                if not BLIND_TILE_APPROACH and o.type not in ('curtain', 'stairs') and \
                        (str(o.type).startswith('terrain') or o.type in ('course_step', 'unknown')) and \
                        not self.stairs_shaped_step(o) and refused_.get(o.id, 0) < 2:
                    # (twice at most per track, then the blind approach as before: R112 E tr1102,
                    # B tr1105, the stairs' line-up spot on triangles 13/29, refused every
                    # time, so neither the tile nor the stairs was ever crossed)
                    refused_[o.id] = refused_.get(o.id, 0) + 1
                    # a tile not in view from the pre-stage pose: no blind APPROACH on its old
                    # pose. L tr1062/tr1023, E961, G957/G958 t1: that APPROACH ended with the
                    # front legs on the real edge (tilt 18-22), every crossing refused after
                    raise Retryable(f'{o.type} {o.id} not in view from the pre-stage pose: no '
                                    'blind approach to a tile')
                # Confirmed earlier but not seen from here (grid course seed 3: a 1.1 m
                # triangles cell 0.6 m in front of the camera gave no detection at all). Line
                # up on where it was seen; SLAM is paused, so the map pose holds still.
                self.get_logger().warn(f'obstacle {o.id} not in view from the pre-stage pose: '
                                       'squaring up on where it was last seen')
                blind = True
                self.square_blind = True
            o = self.track_by_id(obstacle_id)
            robot = self.robot(p['global_frame'])
            fresh = o is not None and (blind or self.is_fresh(o))
            if o is not None and not fresh:
                # Seen from closer, the entry can move enough to start a new track. Switch to a
                # fresh track of the same obstacle if there is one.
                alt = self.fresh_neighbour(o)
                if alt is not None and robot is not None:
                    # not onto a track whose line-up spot is far off: squaring up on one 0.6 m
                    # forward and 0.75 m sideways walked the dog off a cell edge (3x6 round 19
                    # seed 109, a fall)
                    ax, ay, _ = to_robot_frame(robot, self.staging_pose(alt, self.standoff))
                    if abs(ax) > 0.35 or abs(ay) > 0.3:
                        alt = None
                if alt is not None:
                    self.get_logger().info(f'obstacle {o.id} re-detected as {alt.id}, switching')
                    obstacle_id, o, fresh = alt.id, alt, True
            if o is not None and robot is not None:
                ex, ey, eyaw = to_robot_frame(robot, self.staging_pose(o, self.standoff))
                self.get_logger().info(
                    f'square-up error x {ex:+.3f} y {ey:+.3f} m yaw {math.degrees(eyaw):+.1f} deg'
                    f'{"" if fresh else " (obstacle not in view, waiting)"}',
                    throttle_duration_sec=1.0)
            seen = seen or fresh
            if fresh:
                lost_since = None
            elif lost_since is None:
                lost_since = time.monotonic()
            if seen and not blind and lost_since is not None and o is not None and \
                    o.confirmed and time.monotonic() - lost_since > p['square_lost_timeout']:
                # seen at first, then lost for good on the way in (too close for the camera):
                # waiting for it ran 25-36 s per crossing and 60 s a run (546 r216). Line up on
                # where it was last seen, as when it is never seen from here
                self.get_logger().warn(f'obstacle {o.id} lost from view while squaring up: '
                                       'squaring up on where it was last seen')
                blind = True
                self.square_blind = True
                fresh = True
            if BOX_TILES and o is not None and robot is not None and \
                    abs(eyaw) > math.radians(10.0) and \
                    max(abs(self.tilt[0]), abs(self.tilt[1])) > math.radians(8.0):
                # leaning 8+ deg (on a tile or a step edge): no square-up turn here. F CLIMB t2
                # squared up +22 deg on the trial-2 stairs' foot with its track lost from
                # view and fell at 34 deg (caven: turns on terrain in bouts <=30 deg with a
                # pause, none on the stairs)
                self.send_vel()
                raise Retryable(f'square-up {math.degrees(eyaw):+.0f} deg off, leaning '
                                f'{math.degrees(max(abs(self.tilt[0]), abs(self.tilt[1]))):.0f} '
                                'deg: no turn here')
            if o is not None and robot is not None and abs(eyaw) > math.radians(120.0):
                # the line-up faces nearly behind the dog (the track flipped to its other
                # side after the pre-stage walk): a turn on the spot in a tight cell. 559 r518
                # C collided at -142 deg in the start pocket, r515 at -177 deg. Stage again:
                # Nav2 turns with the costmap in view
                self.send_vel()
                raise Retryable(f'square-up {math.degrees(eyaw):+.0f} deg off: the line-up '
                                'faces behind the dog, staging again')
            if o is not None and robot is not None and not fresh and \
                    abs(eyaw) > math.radians(25.0):
                # facing away (a straight drive to the spot ends facing along the drive, Nav2
                # gives up short of the goal heading): the camera can't see it from here. Turn
                # onto where it was seen first; waiting still cost 8-40 s per crossing (3x6
                # round 14 seed 107: stairs at -89 deg, then a cell at -55 deg, both timed out)
                inside_since = None
                if not moving:
                    moving, still_since = True, time.monotonic()
                self.send_vel(0.0, 0.0, clamp(p['square_kyaw'] * eyaw, p['square_max_wz']))
                time.sleep(period)
                continue
            if o is None or robot is None or not fresh:
                self.send_vel()       # wait still until the obstacle is seen again
                inside_since = None
                moving = False
                time.sleep(period)
                continue
            target = self.staging_pose(o, self.standoff)
            ex, ey, eyaw = to_robot_frame(robot, target)
            if ex < -0.05 and self.map is not None:
                # the line-up spot is behind the dog and the wall behind is nearer: line up as
                # far back as fits. Backing on into it hit the wall behind the start cell 6
                # times in 2 minutes (4x6c round 97 seed 516)
                half = self.config.robot_length / 2
                behind = free_distance(Grid.from_msg(self.map), robot[0], robot[1],
                                       robot[2] + math.pi, skip=0.0, max_range=half + 0.6,
                                       half_width=0.15)
                room = max(0.0, behind - half - 0.08)
                if -ex > room + 0.03:
                    st = max(p['cross_standoff'], self.standoff - (-ex - room))
                    if st < self.standoff - 0.01:
                        self.get_logger().info(f'square-up: wall {behind - half:.2f} m behind '
                                               f'the tail, lining up {st:.2f} m out')
                        self.standoff = st
                        target = self.staging_pose(o, self.standoff)
                        ex, ey, eyaw = to_robot_frame(robot, target)
                    if ex < -room:
                        ex = 0.0    # no room to go back further: square up where it is
            if abs(ey) > 0.35:
                # a re-detected entry far to the side: side-stepping 0.5 m blind hit the wall
                # beside the dog (4x6b round 69 seed 504). Line up again instead.
                self.send_vel()
                raise Retryable(f'square-up {ey:+.2f} m to the side: too far to side-step')
            # after half the time, twice the tolerance: a track that jitters by +-3 cm and
            # +-3 deg as it averages new views kept the stairs from ever settling inside 3 cm /
            # 2.5 deg, and two square-ups ate the crossing's minute (4x6b round 66 seed 503)
            k = 2.0 if time.monotonic() - start > p['square_timeout'] / 2 else 1.0
            if abs(ex) < k * p['square_tol_dist'] and abs(ey) < k * p['square_tol_lateral'] \
                    and abs(eyaw) < k * tol_yaw:
                if inside_since is None or (k == 1.0 and
                                            not self.track_settled(hold_target, target)):
                    inside_since, hold_target = time.monotonic(), target
                self.send_vel()
                moving = False
                if time.monotonic() - inside_since > p['square_hold_time']:
                    return o
            else:
                inside_since = None
                # only a real turn or step counts: a 1 cm creep near the tolerance is slow
                big = abs(eyaw) > math.radians(10.0) or abs(ex) > 0.1 or abs(ey) > 0.1
                if big and not moving:
                    moving, still_since = True, time.monotonic()
                elif not big:
                    moving = False
                # no progress on the error for 6 s (pressing a wall and jittering 1 cm+, so
                # the still-pose check never fires): K tr255 t1 drove vy +0.10 into a wall for
                # 162 square-up lines, 10 collisions, from 395 s to 689 s
                err_ = math.hypot(ex, ey) + 0.3 * abs(eyaw)
                if big:
                    if prog_best is None or err_ < prog_best - 0.03:
                        prog_best, prog_t = err_, time.monotonic()
                    elif time.monotonic() - prog_t > 6.0:
                        self.send_vel()
                        if o.type == 'curtain' and abs(ex) < 0.15 and abs(ey) < 0.22 and \
                                abs(eyaw) < math.radians(10.0):
                            # the curtain's doorway is 0.94 m for a 0.37 m dog: 0.2 m off its line
                            # is still inside it (as the square-up timeout above). H tr1131 t2:
                            # stuck at y -0.17, then "blocked there before: not again" x2 in 4 s
                            self.get_logger().warn(
                                f'square-up blocked {ey:+.2f} m to the side of curtain {o.id}: '
                                'inside its doorway, crossing from here')
                            return o
                        raise Retryable(f'square-up blocked: no progress for 6 s (x {ex:+.2f} '
                                        f'y {ey:+.2f} m)')
                else:
                    prog_best = None
                self.send_vel(clamp(p['square_kx'] * ex, p['square_max_vx']),
                              clamp(p['square_ky'] * ey, p['square_max_vy']),
                              clamp(p['square_kyaw'] * eyaw, p['square_max_wz']))
            time.sleep(period)

    def drive_straight(self, distance, speed, gh, state, timeout, check_tilt, reverse=False):
        """Drive `distance` forward (or backward) along the current heading on odometry.

        self.last_along is how far it got. Stalls and timeouts raise Retryable with
        backout = that distance; too much tilt raises Aborted."""
        p = self.p
        period = 1.0 / p['cmd_rate']
        sign = -1.0 if reverse else 1.0
        self.last_along = 0.0
        start_pose = self.robot(p['odom_frame'])
        if start_pose is None:
            raise Aborted(f'no TF {p["odom_frame"]} -> {p["robot_frame"]}')
        x0, y0, yaw0 = start_pose
        c, s = math.cos(yaw0), math.sin(yaw0)
        t0 = time.monotonic()
        best, best_t = 0.0, t0
        last_nose = t0
        # not on the stairs: their top and posts read as a wall at the nose on the SLAM map
        # (round 56, the fixed course stopped 0.40 m up them and waited for a person)
        nose_check = not reverse and state.startswith('CROSS') and \
            getattr(self, 'cross_type', '') not in ('stairs', 'curtain')
        max_tilt = math.radians(p['max_tilt_deg'])
        roll0 = abs(self.tilt[0])
        roll_stop = math.radians(APPROACH_ROLL_STOP) if state == 'APPROACH' and \
            APPROACH_ROLL_STOP > 0 and not reverse else None
        pushed = False
        pitch0 = self.tilt[1]
        pitch_guard = state == 'APPROACH' and not reverse and \
            getattr(self, 'stairs_approach_guard', False)
        while True:
            self.check_cancel(gh)
            r = self.robot(p['odom_frame'])
            now = time.monotonic()
            if pitch_guard and abs(self.tilt[1] - pitch0) > math.radians(STAIRS_APPROACH_PITCH):
                # the stairs approach climbing before AI (real dog stairs6, caven: "it didnt
                # switch to ai mode, and it started to climb"): stop, back off 0.15 m to level
                # ground, and go on to the AI entry from there. Never up them in H-Step
                self.send_vel()
                self.get_logger().warn(
                    f'APPROACH: pitch {math.degrees(self.tilt[1] - pitch0):+.0f} deg at the '
                    f'stairs before AI: stopping, backing 0.15 m, then AI from there')
                self.stairs_approach_guard = False
                self.drive_straight(0.15, p['backout_speed'], gh, 'BACK_OFF',
                                    0.15 / p['backout_speed'] * 3 + 5, False, reverse=True)
                self.hold(0.5, gh)
                return
            if r is None:
                self.send_vel()
                if now - t0 > timeout:
                    raise Aborted(f'{state}: lost odometry TF')
                time.sleep(period)
                continue
            dx, dy = r[0] - x0, r[1] - y0
            along = sign * (c * dx + s * dy)
            lateral = -s * dx + c * dy
            self.last_along = max(0.0, along)
            if along >= distance:
                self.send_vel()
                return
            if along > best + p['stall_progress']:
                best, best_t = along, now
            if check_tilt and max(abs(self.tilt[0]), abs(self.tilt[1])) > max_tilt:
                self.send_vel()
                raise Aborted(f'{state}: tilt {math.degrees(max(map(abs, self.tilt))):.0f} deg '
                              f'over limit, needs a person')
            if roll_stop is not None and abs(self.tilt[0]) - roll0 > roll_stop:
                self.send_vel()
                raise Aborted(f'{state}: rolled {math.degrees(abs(self.tilt[0]) - roll0):.0f} deg '
                              f'during the approach at {along:.2f} m, stopped')
            if now - t0 > timeout:
                self.send_vel()
                raise Retryable(f'{state}: timed out after {along:.2f} of {distance:.2f} m',
                                self.last_along)
            stall_s = p['stepup_stall_time'] if getattr(self, 'stepup', False) and \
                state.startswith('CROSS') else p['stall_time']
            if now - best_t > stall_s and not pushed and not reverse and STALL_PUSH > speed and \
                    state.startswith('CROSS') and \
                    ((getattr(self, 'stepup', False) and getattr(self, 'cross_type', '') != 'stairs')
                     or (STAIRS_PUSH and getattr(self, 'cross_type', '') == 'stairs')) and \
                    not self.wall_stop_near(state, distance, along):
                # one harder push over what stopped it (the pipe, a stairs step), same gait, up
                # to 20 s
                pushed = True
                self.get_logger().warn(f'{state}: stalled at {along:.2f} of {distance:.2f} m at '
                                       f'{speed:.2f} m/s: one push at {STALL_PUSH:.2f} m/s for up '
                                       'to 20 s (caven 2026-11-23)')
                speed = STALL_PUSH
                best_t = now
                timeout = max(timeout, now - t0 + 20.0 + (distance - along) / speed)
                stall_s = 20.0
            if now - best_t > stall_s:
                self.send_vel()
                raise Retryable(f'{state}: stalled at {along:.2f} of {distance:.2f} m '
                                f'(no progress for {stall_s:.0f} s)', self.last_along)
            if nose_check and along > 0.3 and now - last_nose > 0.1 and not self.below_box():
                # stop short of a wall across the end of the cell instead of walking into it
                # (4x6b round 55: every collision in batch B was a 2.2 m blind crossing of a
                # terrain cell in a turn, nose into its far wall)
                last_nose = now
                g = self.robot(p['global_frame'])
                if g is not None and self.map is not None:
                    half = self.config.robot_length / 2
                    free = free_distance(Grid.from_msg(self.map), *g, skip=0.2,
                                         max_range=half + 0.4, half_width=0.15)
                    skip_ = getattr(self, 'nose_skip', None)
                    own = False
                    if skip_ is not None:
                        # the hit, along the crossing's start heading from where it began
                        hx, hy = g[0] + free * math.cos(g[2]), g[1] + free * math.sin(g[2])
                        own = math.cos(skip_[2]) * (hx - skip_[0]) + \
                            math.sin(skip_[2]) * (hy - skip_[1]) < skip_[3]
                    if free < half + 0.12 and not self.curtain_at(g, free) and not own:
                        self.send_vel()
                        raise Retryable(f'{state}: stalled at {along:.2f} of {distance:.2f} m '
                                        f'(a wall {free - half:.2f} m off the nose)',
                                        self.last_along)
            wz = clamp(p['heading_kp'] * wrap_angle(yaw0 - r[2]), p['max_correction_wz'])
            vy = clamp(-p['lateral_kp'] * lateral, p['max_correction_vy'])
            # slow down over the last 10 cm so the dog stops close to the target
            v = speed if distance - along > 0.10 else max(0.04, speed * (distance - along) / 0.10)
            self.send_vel(sign * v, vy, wz)
            self.set_state(state, gh, along / max(distance, 1e-3))
            time.sleep(period)

    def back_out(self, distance, gh):
        """Reverse straight out the way we came, in the current gait, then go to flat gait."""
        d = distance + self.p['backout_margin']
        self.get_logger().warn(f'backing out {d:.2f} m in {self.current_gait}')
        self.set_state('BACK_OUT', gh)
        self.hold(self.p['settle_time'], gh)
        try:
            self.drive_straight(d, self.p['backout_speed'], gh, 'BACK_OUT',
                                d / self.p['backout_speed'] * 3 + 5, True, reverse=True)
        except Overridden:
            raise
        except Aborted as e:
            m_ = re.search(r'stalled at ([0-9.]+) of ([0-9.]+) m', str(e))
            if m_ is None or float(m_.group(1)) < 0.8 * float(m_.group(2)) or self.on_box():
                raise Aborted(f'back-out failed ({e}), needs a person')
            # stalled with 80%+ of the back-out done, level and not up on a box: out, not a
            # case for a person. E tr393 t1: "stalled at 0.33 of 0.35 m, needs a person" by
            # a start-wedge phantom, which then skipped the no-rise write-off
            self.get_logger().warn(f'back-out stalled at {m_.group(1)} of {m_.group(2)} m, '
                                   'level on the floor: taken as out')
            self.send_vel()
        self.set_state('SETTLE', gh)
        self.hold(self.p['settle_time'], gh)
        self.to_flat(gh)

    def on_terrain(self):
        """The track the dog is standing on, if any: its body inside a track's footprint (from a
        body length before the entry to a body length past the far side)."""
        if self.obstacles is None:
            return None
        r = self.robot(self.p['global_frame'])
        if r is None:
            return None
        half = self.config.robot_length / 2
        for t in self.obstacles.obstacles:
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            c, s_ = math.cos(tyaw), math.sin(tyaw)
            along = c * (r[0] - tx) + s_ * (r[1] - ty)
            lat = -s_ * (r[0] - tx) + c * (r[1] - ty)
            if -half + 0.05 < along < max(t.depth, 0.3) + half - 0.05 and \
                    abs(lat) < max(t.face_width, t.entry_width) / 2 + 0.15:
                return t
        return None

    @property
    def walk_gait(self):
        if BOX_TILES:
            # every walk in the step-up gait: on the real course any floor cell may border a
            # ~20 cm box, and in all 8 3x5_real trial rounds the main loss was an H-Step fall at
            # a 19-20 cm edge (pre-stage drives, step-arounds, back-offs). Rugged General is
            # safe on the floor
            return step_up_gait('rug_h_step', BOX_STEP, 'terrain')
        return self.p['walk_gait'] or self.config.flat_gait

    def tile_beyond_end(self, o, robot):
        """How far ahead along the dog's heading the body is clear past the far side of a
        tile-like track lying right beyond o (the tile_beyond test), or None. Depth at least
        1.02 m (a cell seen from the front reads short), capped at 2.4 m."""
        if self.obstacles is None:
            return None
        c, s_ = math.cos(robot[2]), math.sin(robot[2])
        half = self.config.robot_length / 2
        best = None
        for t in self.obstacles.obstacles:
            if t.id == o.id or t.type in ('curtain', 'stairs') or t.crossed:
                continue
            tx, ty, _ = pose_xyyaw(t.entry_pose)
            along = c * (tx - robot[0]) + s_ * (ty - robot[1])
            lat = -s_ * (tx - robot[0]) + c * (ty - robot[1])
            if 0.0 <= along <= 1.5 and abs(lat) <= 0.7:
                # (a full 1.02 m cell and the tail 10 cm past it: 0.9 + half + 0.05 left the
                # hind feet on the pipe tile's far edge behind curtain 1, tilt 12, frozen to the
                # end: B tr240 t2, K tr239 t2, D tr230 t2, about half the trial-2 losses)
                end = along + max(float(t.depth or 0.0), 1.02) + half + 0.10
                best = end if best is None else min(best, end)
        return None if best is None else min(best, 2.4)

    def tile_beyond(self, o, robot):
        """A tile-like track (not o, not a curtain) whose entry lies 0-1.5 m ahead of the dog
        along its heading and within 0.7 m of that line: the far side of o is another box."""
        if self.obstacles is None:
            return False
        c, s_ = math.cos(robot[2]), math.sin(robot[2])
        for t in self.obstacles.obstacles:
            if t.id == o.id or t.type in ('curtain', 'stairs') or t.crossed:
                continue
            tx, ty, _ = pose_xyyaw(t.entry_pose)
            along = c * (tx - robot[0]) + s_ * (ty - robot[1])
            lat = -s_ * (tx - robot[0]) + c * (ty - robot[1])
            if 0.0 <= along <= 1.5 and abs(lat) <= 0.7:
                return True
        return False

    def rise(self):
        """base_link height now minus at the start of this crossing (0 if unknown)."""
        z0 = getattr(self, 'cross_z0', None)
        zt = lookup_z_tilt(self.tf_buffer, self.p['global_frame'], self.p['robot_frame'])
        if z0 is None or zt is None:
            return 0.0
        return zt[0] - z0

    def below_box(self):
        """A box step-up (not the stairs or curtain) whose body has not risen yet: under
        0.08 m up and under 6 deg tilt since the crossing started (a 20-23 cm box lifts the body
        ~0.2 m). Unknown height: False (no change from before)."""
        if not BOX_TILES or not getattr(self, 'stepup', False) or \
                getattr(self, 'cross_type', '') in ('stairs', 'curtain') or \
                getattr(self, 'cross_z0', None) is None:
            return False
        zt = lookup_z_tilt(self.tf_buffer, self.p['global_frame'], self.p['robot_frame'])
        if zt is None:
            return False
        return zt[0] - self.cross_z0 < 0.08 and zt[1] < math.radians(6.0)

    def on_box(self):
        """Under LITE3_BOX_TILES: is the dog on a box tile (its centre on a terrain track's
        footprint, tilted 6+ deg, or 6+ cm above the lowest base_link height seen)?"""
        self.box_why = ''
        if not BOX_TILES:
            return False
        if max(abs(self.tilt[0]), abs(self.tilt[1])) > math.radians(6.0):
            self.box_why = f'tilt {math.degrees(max(map(abs, self.tilt))):.0f} deg'
            return True
        zt = lookup_z_tilt(self.tf_buffer, self.p['global_frame'], self.p['robot_frame'])
        if zt is not None:
            # a low percentile of the heights seen, not the lowest ever: one dip (a trough, a
            # FAST-LIO sink) read every later spot "6+ cm up" and refused its Nav2 legs ("on a
            # box tile: no Nav2 leg" 1.5 -> 4.75 per run in the 3x5_real D runs)
            now = time.monotonic()
            hist = self.__dict__.setdefault('z_hist', collections.deque(maxlen=600))
            if not hist or now - getattr(self, 'z_hist_t', 0.0) > 0.5:
                hist.append(zt[0])
                self.z_hist_t = now
            self.floor_z = float(np.percentile(hist, 10))
            if zt[0] - self.floor_z > 0.06:
                self.box_why = f'z {zt[0] - self.floor_z:+.2f} m over the low floor'
                return True
        # the body's centre on a terrain track's own footprint, not on_terrain()'s body length
        # either side: standing beside triangles 8 and terrain_cell 14 read "on a box" and
        # every pre-stage leg was refused for 470 s (3x5_real trial 1 on 6e419b0)
        r = self.robot(self.p['global_frame'])
        if r is None or self.obstacles is None:
            return False
        for t in self.obstacles.obstacles:
            if not (str(t.type).startswith('terrain') or t.type in ('course_step', 'stairs')):
                continue
            if t.type != 'stairs' and max(float(t.face_width), float(t.depth)) > 1.3:
                continue        # more than a cell: not a tile (L tr1511, course_step 23 w 2.80)
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            c, s_ = math.cos(tyaw), math.sin(tyaw)
            along = c * (r[0] - tx) + s_ * (r[1] - ty)
            lat = -s_ * (r[0] - tx) + c * (r[1] - ty)
            if 0.05 < along < max(t.depth, 0.3) - 0.05 and abs(lat) < t.face_width / 2:
                if self.step_edge_near(r, 0.6) is False:
                    # level, not raised, no LiDAR-measured step edge within 0.6 m: floor
                    # under a wrong track (C15, as the mission's on_box_tile since a787a84).
                    # G tr372 t1: "on a box tile: no Nav2 leg (on course_step 7)" ~40 times in
                    # trial 1's level (2,1) pocket to the end
                    continue
                self.box_why = f'on {t.type} {t.id}'
                return True
        return False

    def on_step_edges(self, m):
        self.step_edges = m
        self.step_edges_t = time.monotonic()

    def step_edge_near(self, robot, r):
        """True if the step-edge map has an edge within r m of the body (half a body length
        either way along the heading), False if none, None with no fresh map."""
        m = getattr(self, 'step_edges', None)
        if m is None or time.monotonic() - getattr(self, 'step_edges_t', 0.0) > 5.0:
            return None
        info = m.info
        res = info.resolution
        data = np.asarray(m.data, dtype=np.int16).reshape(info.height, info.width)
        hl = self.config.robot_length / 2
        c, s_ = math.cos(robot[2]), math.sin(robot[2])
        rr = int(math.ceil(r / res))
        for k in (-1.0, -0.5, 0.0, 0.5, 1.0):
            x, y = robot[0] + k * hl * c, robot[1] + k * hl * s_
            i = int((x - info.origin.position.x) / res)
            j = int((y - info.origin.position.y) / res)
            win = data[max(0, j - rr):max(0, j + rr + 1), max(0, i - rr):max(0, i + rr + 1)]
            if win.size and np.any(win == 100):
                return True
        return False

    def box_prep(self, gh, why):
        """On a box tile: the step-up gait, switched standing still, and its speed cap. Returns
        the speed cap (None when not on a box). 3x5_real B tr4 t2: on a box, to_flat() switched
        to rug_h_step and the 0.61 m DIRECT drive to the pre-stage pose fell off its 20 cm
        edge."""
        if not self.on_box():
            return None
        box_gait = step_up_gait('rug_h_step', BOX_STEP, 'terrain')
        if self.current_gait != box_gait and box_gait in self.config.gaits:
            self.get_logger().info(f'{why}: on a box tile: {box_gait} first')
            self.switch_gait(box_gait, gh)
        return STEPUP_SPEED

    def climb_extra(self, gait, speed):
        """Extra segment time for a step-up onto a box tile: the real dog took 11 s (blocks),
        11-29 s (pipe) and 35-46 s (troughs, up to 23 tries) to climb on in teleop (caven's
        bags 22 Nov), on top of the walk at 0.10 m/s."""
        stepup_gait = step_up_gait('rug_h_step', BOX_STEP, 'terrain')
        return 60.0 if (self.stepup or (BOX_TILES and gait == stepup_gait)) and \
            speed <= STEPUP_SPEED + 1e-6 else 0.0

    def to_flat(self, gh):
        """Back to the walking gait, but not onto the flat gait while on terrain: its 4 cm step
        limit is how the dog fell after backing out onto a cell (Gazebo, tight grid round 1).
        On a box tile (LITE3_BOX_TILES): the step-up gait instead."""
        if self.box_prep(gh, 'to walk gait') is not None:
            return
        walk = self.walk_gait
        if self.current_gait == walk:
            return
        if walk == self.config.flat_gait and self.current_gait is not None:
            t = self.on_terrain()
            if t is not None:
                self.get_logger().warn(f'still on {t.type} {t.id}: staying in '
                                       f'{self.current_gait}')
                return
        self.switch_gait(walk, gh)

    # ---------------------------------------------------------------- action
    def clear_local_costmap(self):
        """Clear the Nav2 costmaps. Best effort, waits at most 1 s for each."""
        for client in self.clear_clients:
            if not client.service_is_ready():
                continue
            fut = client.call_async(self._clear_req())
            end = time.monotonic() + 1.0
            while not fut.done() and time.monotonic() < end:
                time.sleep(0.02)
            self.get_logger().info(f'{client.srv_name}: ' + ('cleared' if fut.done() else
                                                              'did not answer'))

    def slam_pause(self, pause):
        """Pause or resume SLAM. The service toggles, so only call it when the state changes.
        The scan gate (lite3_navigation scan_gate) is closed too: the pause service alone did
        not hold map -> odom still through the curtain (30 of 42 jumps came while "paused")."""
        if pause != getattr(self, 'slam_held', False):
            self.slam_held = pause
            self.hold_pub.publish(Bool(data=bool(pause)))
        if self.slam_client is None or pause == self.slam_paused:
            return
        if not self.slam_client.service_is_ready():
            if pause:
                self.get_logger().info(f'{self.p["slam_pause_service"]} not available: '
                                       'not pausing SLAM', throttle_duration_sec=60.0)
            return
        fut = self.slam_client.call_async(self._pause_req())
        end = time.monotonic() + 2.0
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.02)
        if fut.done():
            self.slam_paused = pause
            self.get_logger().info('SLAM ' + ('paused' if pause else 'resumed'))
        else:
            self.get_logger().warn('SLAM pause service did not answer')

    def wall_stop_near(self, state, distance, along):
        """True in the last 0.45 m of the last step of a crossing cut short to stop at a wall
        or the course outline: a stall there is the wall, not the tile (caven card 2026-11-25:
        no 0.3 m/s stall push into a wall)"""
        if not getattr(self, 'wall_capped', False) or distance - along > 0.45:
            return False
        m = re.match(r'CROSS:(\d+)/(\d+)$', state)
        if m is None or m.group(1) != m.group(2):
            return False
        self.get_logger().warn(f'{state}: stalled at {along:.2f} of {distance:.2f} m, within '
                               '0.45 m of the planned stop at a wall: no stall push into it '
                               '(caven 2026-11-25)')
        return True

    def cap_at_wall(self, o, plan):
        """Shorten the plan so the nose stops wall_clearance short of a wall straight ahead on
        the SLAM map, but never so short that base_link doesn't reach the far side."""
        p = self.p
        t = self.config.type_by_name(o.type)
        # set when the plan is cut to stop short of a wall or the course outline: a stall in
        # its last 0.45 m is the wall, and gets no stall push (caven card 2026-11-25)
        # (or the curtain's box-tile plan cut at a wall / the outline: no stall push there
        # either, F tr1567 t1)
        self.wall_capped = bool(getattr(self, 'curtain_capped', False))
        self.curtain_capped = False
        if p['wall_clearance'] < 0 or self.map is None or (t is not None and t.push_through):
            return plan
        robot = self.robot(p['global_frame'])
        if robot is None:
            return plan
        # (nor a stairs-shaped track under another label: it goes through STAIRS and the AI
        # gait too, never cut short or refused at the outline, caven 2026-11-25 card)
        if BOX_TILES and self.grid is not None and o.type != 'stairs' and \
                not self.stairs_shaped_step(o):
            # never past the course outline, wall on the map or not (as the curtain's
            # carry-through): G tr554 t1 planned 2.21 m west over trial 1's triangles from x
            # 1.58, 0.6 m past the outer wall (missing from the map there), and stalled into it
            (gx, gy, gyaw), (xmin, xmax, ymin, ymax), _ = self.grid
            u0 = math.cos(gyaw) * (robot[0] - gx) + math.sin(gyaw) * (robot[1] - gy)
            v0 = -math.sin(gyaw) * (robot[0] - gx) + math.cos(gyaw) * (robot[1] - gy)
            du, dv = math.cos(robot[2] - gyaw), math.sin(robot[2] - gyaw)
            t_out = float('inf')
            for d_, lo_, hi_, p_ in ((du, xmin, xmax, u0), (dv, ymin, ymax, v0)):
                if d_ > 1e-3:
                    t_out = min(t_out, (hi_ - p_) / d_)
                elif d_ < -1e-3:
                    t_out = min(t_out, (lo_ - p_) / d_)
            # (base_link 0.60 m+ off the outline, not half a body + 0.15: room to turn on the
            # tile there. E tr603 t1 stopped at (0.41,1.50) on trial 1's triangles, the west
            # wall inside the turning circle, every turn refused for 370 s)
            cap = t_out - max(self.config.robot_length / 2 + 0.15, 0.60)
            total = sum(seg.distance for seg in plan)
            if cap < total and cap > p['cross_standoff'] + 0.35:
                # never a stop straddling the edge (caven): the cut must take base_link half a
                # body + 0.10 m past the entry edge. D tr890 t1: 0.76 m from the triangles' edge,
                # cut to 0.87 m, stopped 0.11 m past it, tilt 38, fell
                ex_, ey_, _ = pose_xyyaw(o.entry_pose)
                to_edge = math.cos(robot[2]) * (ex_ - robot[0]) + \
                    math.sin(robot[2]) * (ey_ - robot[1])
                if cap < to_edge + self.config.robot_length / 2 + 0.10:
                    raise Aborted(f'{o.type} {o.id}: the course outline {t_out:.2f} m ahead '
                                  f'cuts the crossing to {cap:.2f} m, {cap - to_edge:+.2f} m '
                                  'past its edge: it would stop straddling the edge')
                self.get_logger().info(f'the course outline {t_out:.2f} m ahead: crossing '
                                       f'{o.type} {o.id} {cap:.2f} m, not {total:.2f}')
                plan = cap_plan(plan, cap)
                self.wall_capped = True
        # Only look beyond the obstacle: the scan slice sees the obstacle's own high parts (the
        # triangles' ramps and ledge), and stopping on them left the dog on a 19 deg ramp in
        # Gazebo when it switched back to the flat gait.
        far = p['cross_standoff'] + (t.extent(o.depth) if t is not None else o.depth)
        # not when it was planned as the curtain: its track flipped to terrain_cell mid-cross,
        # the cloth read as a wall behind the edge, and the real curtain was given up for good
        # (4x6b_boards round 153 seed 514)
        if o.type not in LEDGE_TYPES and o.depth < 0.15 and \
                getattr(self, 'planned_type', '') != 'curtain':
            # an edge with a wall right behind it is the wall's foot, not a step onto a cell:
            # 4x6b round 75 seed 504 drove into the outer wall 3 times over a "terrain_cell"
            # 0.05 m deep, 6 cm in front of it
            ex, ey, _ = pose_xyyaw(o.entry_pose)
            along = math.cos(robot[2]) * (ex - robot[0]) + math.sin(robot[2]) * (ey - robot[1])
            behind = free_distance(Grid.from_msg(self.map), *robot, skip=max(0.2, along + 0.08),
                                   max_range=along + 0.6)
            if behind < along + 0.35:
                raise Aborted(f'{o.type} {o.id} {NOT_PASSABLE} (a wall {behind - along:.2f} m '
                              'behind its edge: a wall foot, not a step)')
        skip = far + 0.05
        if o.type not in LEDGE_TYPES:
            # a low flat cell has no high parts of its own: skip only what was measured. The
            # 1.1 m cell extent of a 6 cm deep edge skipped the wall across the turn cell's far
            # side 1.4 m ahead, 5 collisions (4x6b round 72 seed 501)
            skip = min(skip, p['cross_standoff'] + max(o.depth, 0.3) + 0.05)
        free = free_distance(Grid.from_msg(self.map), *robot, skip=skip)
        allowed = free - self.config.robot_length / 2 - p['wall_clearance']
        total = sum(seg.distance for seg in plan)
        if allowed >= total:
            return plan
        # only for a track the detector couldn't type: a typed cell's depth often runs on into
        # the next cell, and the 'wall' was the curtain cloth one cell on (round 8 seed 1
        # refused its first cell twice and never moved)
        if o.type == 'unknown' and free - self.config.robot_length / 2 < far - 0.25 and \
                not self.curtain_at(robot, free):
            # the wall is right at its far edge (the last cell of a row against the outer
            # wall): the nose hits it with the dog still on the cell, and there is no floor
            # past it to turn on (challenge round 5, seed 3: pinned there for 200 s)
            raise Aborted(f'{o.type} {o.id} {NOT_PASSABLE} (wall {free:.2f} m ahead, no room '
                          'past its far edge)')
        half = self.config.robot_length / 2
        turn_stop = min(free, far + 0.05) - half - 0.15
        if free < far + 0.2 and turn_stop > p['cross_standoff'] + 0.35 and \
                o.type != 'stairs' and not self.curtain_at(robot, free):
            # a wall right across its far edge: a terrain cell in a 90 deg turn (caven
            # 2026-11-11; 4x5 round 20 seed 309 crossed two cells into the wall). Stop in the
            # middle of the last cell, nose ~0.15 m off the wall, and turn there
            self.get_logger().info(f'wall {free:.2f} m ahead at the far edge of the {o.type}: '
                                   f'a cell in a turn, crossing {turn_stop:.2f} m to its middle')
            self.wall_capped = True
            return cap_plan(plan, turn_stop)
        if allowed < far + half + 0.05 and o.type == 'stairs':
            # always all the way off the stairs: the "wall" behind them is their own top step
            # or rail in the scan slice (the course's stairs, 0.95 m: it stopped 0.65 m in, on
            # the stairs, and never found a plan out from there; the cell after the stairs is
            # always flat floor, caven 2026-11-11)
            # (far is base_link at their far edge: + half a body + 0.05 so the tail is off the
            # last step too. E tr114 t2: "crossing the 0.95 m off them anyway", the hind feet
            # on the step down, "raised +0.075, tilt 17", every move after refused; the real
            # wall was 2.3 m on. The stall handling covers a real wall)
            far_off = far + half + 0.05
            # (no nose-off stop at a "wall" past the far edge, 3b37234 reverted: A tr190 t2
            # read "wall 1.10 m ahead, past the far edge (0.95 m)", stopped at 0.72 m with the
            # hind feet on the steps and froze at tilt 25 to the end. That wall was the stairs'
            # own far side in the scan; the trial-2 landing cell is 1.02 m of open floor)
            self.get_logger().warn(f'wall {free:.2f} m ahead behind the stairs: crossing the '
                                   f'{far_off:.2f} m off them anyway')
            allowed = max(allowed, far_off)
        elif allowed < far:
            # off it, but never nose into the wall: "wall 0.50 m ahead ... crossing 0.45 m"
            # put the nose 0.28 m into it, every round at the same course_step (4x6b seed 502,
            # rounds 58, 62, 68, 71)
            stop = free - self.config.robot_length / 2 - 0.05
            allowed = max(0.0, min(far, stop))
            self.get_logger().warn(f'wall {free:.2f} m ahead, too close behind the {o.type}: '
                                   f'crossing {allowed:.2f} m (off it at {far:.2f} m)')
        if allowed >= total:
            return plan
        self.get_logger().info(f'wall {free:.2f} m ahead on the map: crossing {allowed:.2f} m '
                               f'instead of {total:.2f} m')
        self.wall_capped = True
        return cap_plan(plan, allowed)

    def wall_at_nose(self):
        """Is the SLAM map (or the touch) blocked within 0.15 m of the nose?"""
        robot = self.robot(self.p['global_frame'])
        if robot is None or self.map is None:
            return False
        half = self.config.robot_length / 2
        free = free_distance(Grid.from_msg(self.map), *robot, skip=0.2, max_range=half + 0.4,
                             half_width=0.15)
        return free < half + 0.15

    def curtain_at(self, robot, dist, tol=0.4):
        """Is the 'wall' dist m straight ahead a curtain track (its cloth is a wall to the
        scan; round 6 seed 1 refused the first cell for the curtain one cell on)?"""
        if self.obstacles is None:
            return False
        c, s_ = math.cos(robot[2]), math.sin(robot[2])
        for t in self.obstacles.obstacles:
            if t.type != 'curtain':
                continue
            tx, ty, _ = pose_xyyaw(t.entry_pose)
            along = c * (tx - robot[0]) + s_ * (ty - robot[1])
            lat = -s_ * (tx - robot[0]) + c * (ty - robot[1])
            if abs(along - dist) < tol + t.depth and abs(lat) < 0.5:
                return True
        return False

    def stairs_shaped_step(self, o):
        """caven 2026-11-25 card ("Yes, H-Step when stairs-shaped"): a course_step with
        rail-high sides (0.60 m to RAIL_MAX over the floor) and a 0.6-1.0 m face, no confirmed
        curtain within 0.75 m, is crossed as the stairs (their plan, H-Step), not as a 20 cm
        box in rugged General. Measured: no tile stands 0.60 m+ tall. Sim I tr298/tr289: the
        real stairs read as course_step and were climbed in rugged General.
        Widened to any tile-like type (caven 2026-11-25 card "Yes, any tile-like type"):
        terrain types (triangles, blocks, ...) and unknown too. H tr395 / A tr360: trial 2's real
        stairs typed triangles, h 0.62, climbed in rugged General."""
        if o is None:
            return False
        ty_ = str(o.type)
        if not (ty_ in ('course_step', 'unknown') or ty_.startswith('terrain')):
            return False
        from .obstacle_types import RAIL_MAX
        h = float(getattr(o, 'max_height', 0.0) or 0.0)
        w = float(getattr(o, 'face_width', 0.0) or 0.0)
        # (0.55, was 0.60: caven 2026-11-25 card "Yes, 0.55 m"; A tr443 t2's real stairs read
        # h 0.57 as triangles and were climbed in rugged General)
        # (0.50 m with an 18 cm+ step: caven 2026-11-25 card "Yes, 0.50 m"; H tr539 t2's real
        # stairs read h 0.54, step 0.19, w 0.76, typed triangles and crossed in rugged General)
        step_ = float(getattr(o, 'entry_step_height', 0.0) or 0.0)
        h_min = 0.50 if step_ >= 0.18 else 0.55
        if not (h_min <= h <= RAIL_MAX and 0.6 <= w <= 1.0):
            return False
        if float(getattr(o, 'depth', 0.0) or 0.0) < 0.10:
            # a thin wall, not stairs (real stairs read d 0.13+): G tr1575, d 0.09 h 0.77
            # "crossing it as the stairs" x6, 6 collisions
            return False
        if 0.0 < step_ < 0.08:
            # a measured first step under 0.08 m: no stairs. K tr1632 t1: course_step 21 step
            # 0.06 h 0.95 crossed as stairs-shaped. (0.08, not the 0.12 retype floor: trial 2's
            # stairs read step 0.097-0.10, D tr1645 crossed in rug_general on 0.12)
            return False
        if step_ > (0.25 if h >= 0.75 else STAIRS_SHAPED_MAX_STEP):
            # (up to 25 cm when 0.75 m+ tall: caven 2026-11-26 card "Yes, over 22 cm ok if
            # 0.75 m+ tall"; the real stairs read step 0.23 h 0.86 on the dog, no tile is that tall)
            # a first step over 22 cm is no stairs (caven 2026-11-25 card "Yes, not over 22
            # cm"; B tr608 t2: troughs/pipe at step 0.24 h 0.60 crossed in H-Step, fell at a
            # 16 cm edge). Real stairs read 0.14-0.19
            return False
        ox, oy, _ = pose_xyyaw(o.entry_pose)
        for t in (self.obstacles.obstacles if self.obstacles is not None else []):
            if t.type == 'curtain' and t.confirmed and t.id != o.id:
                cx, cy, _ = pose_xyyaw(t.entry_pose)
                if math.hypot(cx - ox, cy - oy) < 0.75:
                    return False
        return True

    def plan_type(self, o):
        """The type whose plan and gait a crossing of o uses."""
        return 'stairs' if self.stairs_shaped_step(o) or self.vlm_stairs(o) else o.type

    def vlm_stairs(self, o):
        """STAIRS_CHECK said yes for this track (stairs_check.py)."""
        return o is not None and self.__dict__.get('stairs_verdicts', {}).get(o.id) is True and \
            self.__dict__.get('stairs_fills', {}).get(o.id) is not False

    def depth_stairs(self, gh):
        """DEPTH_STAIRS (depth_stairs.py, caven 26 Nov: next to STAIRS_CHECK, not instead):
        one depth snapshot of up to 5 clouds squared up at the line-up spot, each read in the
        dog's heading frame from the camera. The majority verdict and its medians, or None
        (off, or no cloud came). LITE3_DEPTH_STAIRS=false turns it off."""
        import os
        if os.environ.get('LITE3_DEPTH_STAIRS', 'true').lower() in ('0', 'false', 'off', 'no'):
            return None
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import PointCloud2
        from std_msgs.msg import Float32
        from .depth_stairs import frame_verdict, majority, log_line
        topic = os.environ.get('LITE3_DEPTH_STAIRS_TOPIC', '/lite3_nav/relay/camera')
        got = []
        sub = self.create_subscription(
            PointCloud2, topic, lambda m: got.append(m) if len(got) < 5 else None,
            qos_profile_sensor_data, callback_group=self.cb)
        try:
            pub = self.__dict__.get('_snap_pub')
            if pub is None:
                pub = self._snap_pub = self.create_publisher(Float32, '/lite3_nav/depth_snapshot',
                                                             10)
            for k in range(2):
                # (the relay may end a pull after 1-2 frames: a second trigger for more)
                pub.publish(Float32(data=1.5))
                end = time.monotonic() + 1.8
                while len(got) < 5 and time.monotonic() < end:
                    self.send_vel()
                    time.sleep(0.1)
                if len(got) >= 3:
                    break
        finally:
            self.destroy_subscription(sub)
        frames = []
        for msg in got:
            try:
                tf = self.tf_buffer.lookup_transform(self.p['robot_frame'], msg.header.frame_id,
                                                     Time())
            except Exception:
                continue
            q, t_ = tf.transform.rotation, tf.transform.translation
            x_, y_, z_, w_ = q.x, q.y, q.z, q.w
            R = np.array([[1 - 2 * (y_ * y_ + z_ * z_), 2 * (x_ * y_ - z_ * w_), 2 * (x_ * z_ + y_ * w_)],
                          [2 * (x_ * y_ + z_ * w_), 1 - 2 * (x_ * x_ + z_ * z_), 2 * (y_ * z_ - x_ * w_)],
                          [2 * (x_ * z_ - y_ * w_), 2 * (y_ * z_ + x_ * w_), 1 - 2 * (x_ * x_ + y_ * y_)]])
            offs = {f.name: f.offset for f in msg.fields}
            if not all(c in offs for c in 'xyz') or not msg.point_step:
                continue
            raw = np.frombuffer(bytes(msg.data), np.uint8).reshape(-1, msg.point_step)
            xyz = np.stack([raw[:, offs[c]:offs[c] + 4].copy().view(np.float32)[:, 0]
                            for c in 'xyz'], 1)
            xyz = xyz[np.isfinite(xyz).all(1)]
            b = xyz @ R.T     # base_link axes, measured from the camera
            frames.append(frame_verdict(b[:, 0], b[:, 1] + t_.y, b[:, 2]))
        if not frames:
            self.get_logger().info(f'DEPTH_STAIRS: no depth cloud on {topic}: STAIRS_CHECK alone')
            return None
        res = majority(frames)
        self.get_logger().info(log_line(res))
        return res

    def depth_recentre(self, res, gh):
        """|centre| over 0.06 m from DEPTH_STAIRS: one slow sideways move by it (at most
        0.15 m) on the floor at the line-up, level only."""
        c = res[3].get('centre') if res else None
        if c is None or abs(c) <= 0.06 or \
                max(abs(self.tilt[0]), abs(self.tilt[1])) > math.radians(6.0):
            return
        d = min(abs(c), 0.15)
        self.get_logger().info(f'DEPTH_STAIRS: the stairs centre {c:+.2f} m off the heading: '
                               f'{d:.2f} m {"left" if c > 0 else "right"} once')
        sp = 0.08
        end = time.monotonic() + d / sp
        while time.monotonic() < end:
            self.send_vel(0.0, math.copysign(sp, c), 0.0)
            time.sleep(1.0 / self.p['cmd_rate'])
        self.send_vel()
        time.sleep(0.5)

    def stairs_check(self, o, gh):
        """STAIRS_CHECK (stairs_check.py) once per track, squared up at the line-up spot, on the
        real dog (curtain_check 'vlm'). caven 26 Nov 11:48Z: every stairs candidate (typed
        stairs, or stairs-shaped by size) is checked: a clear "no" is not climbed; stairs not
        filling most of the frame get one more square-up and the question again; no answer
        climbs on shape. A borderline track (0.40 m+, not stairs-shaped) takes the stairs plan
        on a yes, else crosses as before. Returns the track (re-squared or not)."""
        import os
        if self.p.get('curtain_check') != 'vlm' or \
                os.environ.get('LITE3_STAIRS_CHECK', 'true').lower() in ('0', 'false', 'off', 'no'):
            return o
        ty_ = str(o.type)
        h = float(getattr(o, 'max_height', 0.0) or 0.0)
        cand = ty_ == 'stairs' or self.stairs_shaped_step(o)
        if not cand and (h < 0.40 or not (ty_ in ('stairs?', 'unknown', 'course_step') or
                                          ty_.startswith('terrain'))):
            return o
        verdicts = self.__dict__.setdefault('stairs_verdicts', {})
        dres = None
        if o.id not in verdicts:
            from .curtain import CurtainView
            from .stairs_check import STAIRS_CHECK
            self.set_state('STAIRS_CHECK', gh)
            self.send_vel()
            try:
                dres = self.depth_stairs(gh)
                self.__dict__.setdefault('depth_verdicts', {})[o.id] = dres[0] if dres else None
                if dres and dres[0] == 'stairs':
                    st_ = dres[3].get('step') if len(dres) > 3 else None
                    g_ = self.robot(self.p['global_frame'])
                    if st_ is not None and g_ is not None:
                        # where the first riser is on the map, from the depth camera (x is
                        # base_link axes from the camera, 0.25 m ahead of base_link): the track
                        # can be stale by 0.4 m (real dog stairs6: "already in line 1.04 m",
                        # riser 0.65 m off, refused as "a wall 0.60 m ahead")
                        d_ = float(st_) + float(os.environ.get('LITE3_DEPTH_CAM_X', '0.25'))
                        self.__dict__.setdefault('depth_riser', {})[o.id] = (
                            g_[0] + d_ * math.cos(g_[2]), g_[1] + d_ * math.sin(g_[2]))
                    self.depth_recentre(dres, gh)
            except (Aborted, Retryable):
                raise
            except Exception as e:      # a bug in the depth check: STAIRS_CHECK alone
                self.get_logger().error(f'DEPTH_STAIRS failed: {e!r}; STAIRS_CHECK alone')
            try:
                v, fills, frac = STAIRS_CHECK(CurtainView(self, o))
                if v is True and fills is False and not getattr(self, '_stairs_probe', False):
                    self.get_logger().info(f'STAIRS_CHECK: {ty_} {o.id}: the stairs, but not '
                                           'filling the frame: squaring up once more')
                    o = self.square_up(o.id, gh)
                    self.set_state('STAIRS_CHECK', gh)
                    self.send_vel()
                    v2, fills, frac = STAIRS_CHECK(CurtainView(self, o))
                    v = v if v2 is None else v2
                verdicts[o.id] = v
                self.__dict__.setdefault('stairs_fills', {})[o.id] = fills
            except (Aborted, Retryable):
                raise
            except Exception as e:      # a bug in the check: as before
                self.get_logger().error(f'STAIRS_CHECK failed: {e!r}; crossing as before')
                verdicts[o.id] = None
        v = verdicts[o.id]
        if cand and self.__dict__.get('depth_verdicts', {}).get(o.id) == 'box' and v is not True:
            # a first face over 0.35 m (furniture, the kitchen unit at 1.1 m) and no clear VLM
            # yes: not climbing it
            raise Aborted(f'DEPTH_STAIRS: {ty_} {o.id} (h {h:.2f}) has a tall first face and '
                          f'STAIRS_CHECK gave no clear yes: not climbing it: {NOT_PASSABLE}')
        if v is False and cand:
            raise Aborted(f'STAIRS_CHECK: {ty_} {o.id} (h {h:.2f}) is not the stairs (VLM "no" '
                          f'twice): not climbing it: {NOT_PASSABLE}')
        dv = self.__dict__.get('depth_verdicts', {}).get(o.id)
        fills_ = self.__dict__.get('stairs_fills', {}).get(o.id)
        g_ = self.robot(self.p['global_frame'])
        rz = self.__dict__.get('depth_riser', {}).get(o.id)
        riser_ok = True
        if rz is not None and g_ is not None and getattr(o, 'entry_pose', None) is not None:
            # the depth riser must be this track's face, not stairs behind it (full run 26 Nov:
            # terrain_cell 42 h 0.43, riser 0.75 m on, the real stairs beyond the tile)
            ex_, ey_, _ = pose_xyyaw(o.entry_pose)
            c_, s_ = math.cos(g_[2]), math.sin(g_[2])
            riser_ok = abs((c_ * (rz[0] - g_[0]) + s_ * (rz[1] - g_[1])) -
                           (c_ * (ex_ - g_[0]) + s_ * (ey_ - g_[1]))) < 0.35
        # (only 0.55 m+ tracks or stairs-shaped ones, and never on a VLM yes that does not fill
        # the frame: full run 26 Nov, "is stairs yes, fills frame no (0.25)" twice on
        # terrain_cell 42 h 0.43 with the stairs beyond it, retyped and crossed in AI)
        tall_ = h >= 0.55 or cand
        if o.type != 'stairs' and tall_ and fills_ is not False and (
                v is True or (dv == 'stairs' and v is not False and riser_ok)):
            # the VLM said stairs, or the depth camera saw stairs and the VLM no clear no: the
            # stairs from here on, whatever the track's own type or height (caven 26 Nov
            # stairs_one: "is stairs yes" and "stairs-like 4/4" on a terrain_cell at h 0.66,
            # crossed in H-Step behind a wall cap and never entered AI)
            o = copy.copy(o)
            o.type = 'stairs'
            self.__dict__.setdefault('stairs_retyped', set()).add(o.id)
            self.__dict__.setdefault('stairs_check_from', {})[o.id] = ty_
            self.get_logger().warn(f'STAIRS_CHECK: {ty_} {o.id} retyped stairs (VLM {v}, '
                                   f'depth {dv}): the AI stairs')
        if o.type == 'stairs' and rz is not None and g_ is not None and v is not False and \
                riser_ok:
            # line up on the depth camera's riser, not the (stale) track entry
            o = copy.deepcopy(o)
            o.entry_pose.position.x, o.entry_pose.position.y = rz
            along = math.cos(g_[2]) * (rz[0] - g_[0]) + math.sin(g_[2]) * (rz[1] - g_[1])
            self.standoff = max(0.0, along)
            self.__dict__.setdefault('depth_posed', set()).add(o.id)
            self.get_logger().info(f'DEPTH_STAIRS: {o.type} {o.id}: first riser {along:.2f} m '
                                   'ahead by the depth camera: lining up on it')
        self.get_logger().info(f'STAIRS_CHECK: {ty_} {o.id} h {h:.2f}: '
                               + ('the stairs: crossing with the stairs plan' if v else
                                  'not the stairs: crossing as before' if v is False else
                                  'no answer: ' + ('climbing on its shape' if cand else
                                                   'crossing as before')))
        return o

    def multi_cell(self, o, plan):
        """A track deeper than multi_cell_depth is cells back to back that the detector saw as
        one: cross it all in multi_cell_gait, whatever the first cell needed."""
        self.curtain_capped = False
        if self.stairs_shaped_step(o):
            self.get_logger().info(f'{o.type} {o.id}: stairs-shaped (h {o.max_height:.2f}, face '
                                   f'{o.face_width:.2f}): crossing it as the stairs')
            return plan
        t = self.config.type_by_name(o.type)
        gait = self.p['multi_cell_gait']
        tight = self.p['walk_gait'] == gait
        if BOX_TILES and o.type == 'curtain' and plan:
            # a box tile can sit right behind the cloth (both real test mazes): the whole
            # crossing in the step-up gait at its speed. "walking terrain on both sides,
            # crossing 1.19 m in rug_h_step" fell at the pipe box's edge behind the cloth
            # (3x5_real trial 2 on d6d0a70)
            gait = step_up_gait('rug_h_step', BOX_STEP, 'terrain')
            # everything below is measured from where the dog stands now (the line-up, before
            # the approach), the plan from the crossing start after it: the plan's total made
            # robot-relative here and back at the end. F tr1589 / tr1567 t1: the outline cut
            # 1.25 m from the line-up ran 1.25 m from after a ~0.5 m approach, nose into the
            # west wall
            ap_ = max(0.0, float(getattr(self, 'standoff', self.p['cross_standoff'])) -
                      self.p['cross_standoff'])
            total = sum(seg.distance for seg in plan) + ap_
            robot = self.robot(self.p['global_frame'])
            far = self.tile_beyond_end(o, robot) if robot is not None else None
            # the tracked tile's own far edge (tile_beyond_end adds half a body + 0.10 past it)
            tile_far = far - self.config.robot_length / 2 - 0.10 if far is not None else None
            if far is not None:
                # the tile starts at the cloth at the earliest: its far side is a full cell past
                # the cloth whatever its track's entry says. E tr245 t2: the tile track's entry
                # read 0.02 m ahead of the line-up (the cloth 0.3 m on), 1.44 m left the hind
                # feet on the pipe tile (it spans the cloth to 1.02 m past it), tilt 12 to the end
                cx_, cy_, _ = pose_xyyaw(o.entry_pose)
                cl_ = math.cos(robot[2]) * (cx_ - robot[0]) + math.sin(robot[2]) * (cy_ - robot[1])
                if cl_ > 0.0:
                    far = min(max(far, cl_ + 1.02 + self.config.robot_length / 2 + 0.10), 2.4)
            if far is None and robot is not None:
                # no tile tracked behind the cloth (the cloth hides it): the same full cell past
                # it anyway, a box tile may be there and a stop on it straddles its edge or
                # sits on its pipe. Trial 2's pipe tile starts at curtain 1: E tr383/tr374/
                # tr361, A tr373, G tr381 t2 all ended the crossing on it at tilt 12-28 and
                # never got off. The wall cap below still stops it short of a wall
                cx_, cy_, _ = pose_xyyaw(o.entry_pose)
                cl_ = math.cos(robot[2]) * (cx_ - robot[0]) + math.sin(robot[2]) * (cy_ - robot[1])
                if cl_ > 0.0:
                    far = min(cl_ + 1.02 + self.config.robot_length / 2 + 0.10, 2.4)
            if far is not None and far > total:
                # a tracked tile behind the cloth: on over all of it in the same move, not a
                # stop on its middle. A tr80 t2: the 1.16 m crossing onto the pipe tile ended
                # with the pipe under the body and fell at 32 deg (the pipe sits mid-tile)
                self.get_logger().info(f'curtain {o.id}: a tile behind it: on to its far side, '
                                       f'{far:.2f} m, not {total:.2f}')
                total = far
            if robot is not None and self.map is not None:
                # a wall across the tile's far side (trial 1: the blocks tile behind the cloth
                # ends at the outer wall): stop with the nose 0.15 m off it, the body on the
                # tile's middle, room for the stepped turn. E tr101 t1 / A tr94 t1 crossed 1.18
                # m into that wall and wedged at (0.34,3.6), every 30 deg turn stalled. Looked
                # for past the cloth only (it can read as a wall on the map)
                half = self.config.robot_length / 2
                ex, ey, _ = pose_xyyaw(o.entry_pose)
                along = math.cos(robot[2]) * (ex - robot[0]) + math.sin(robot[2]) * (ey - robot[1])
                free = free_distance(Grid.from_msg(self.map), *robot,
                                     skip=max(0.2, along + 0.25), max_range=total + half + 0.5,
                                     half_width=0.22)
                cap = free - max(half + 0.15, 0.60)     # (room to turn there, F tr607 t1)
                if cap < total and cap >= along + half + 0.1:
                    self.get_logger().info(f'curtain {o.id}: a wall {free:.2f} m ahead past the '
                                           f'cloth: crossing {cap:.2f} m, not {total:.2f}')
                    total = cap
                    self.curtain_capped = True
            if robot is not None and self.grid is not None:
                # nor past the course outline, wall on the map or not: E tr474 t1 crossed curtain
                # 6 west 2.15 m from x 1.9, trial 1's west wall at x 0 missing from the map
                # there (a ~1.8 m hole at y 3.4-3.8 in many runs), into the wall, tilt 19.8
                (gx, gy, gyaw), (xmin, xmax, ymin, ymax), _ = self.grid
                half = self.config.robot_length / 2
                u0 = math.cos(gyaw) * (robot[0] - gx) + math.sin(gyaw) * (robot[1] - gy)
                v0 = -math.sin(gyaw) * (robot[0] - gx) + math.cos(gyaw) * (robot[1] - gy)
                du, dv = math.cos(robot[2] - gyaw), math.sin(robot[2] - gyaw)
                t_out = float('inf')
                for d_, lo_, hi_, p_ in ((du, xmin, xmax, u0), (dv, ymin, ymax, v0)):
                    if d_ > 1e-3:
                        t_out = min(t_out, (hi_ - p_) / d_)
                    elif d_ < -1e-3:
                        t_out = min(t_out, (lo_ - p_) / d_)
                ex, ey, _ = pose_xyyaw(o.entry_pose)
                along = math.cos(robot[2]) * (ex - robot[0]) + math.sin(robot[2]) * (ey - robot[1])
                # (0.80 m off the outline, not 0.60: pose error. F tr1567 t1 and ~9 of F's
                # last 15 trial-1 runs: cut to 0.60 m off it, the push took the nose into the
                # west wall on the blocks, no room to turn, frozen)
                cap = t_out - max(half + 0.15, 0.80)    # (room to turn there, E tr603 t1)
                if cap < total:
                    # (never past the outline: with the outline nearer than the tail clearing
                    # the cloth, just clear of the cloth, not the whole plan. F tr540 t1 planned
                    # 1.59-1.75 m west from x 1.90 into trial 1's west wall, hit it twice)
                    cap = max(cap, along + half + 0.1)
                    if cap < total and tile_far is not None and \
                            abs(cap - tile_far) < half + 0.10:
                        # the cut ends with the body across the tracked tile's far edge (never
                        # a stop straddling an edge): stop with the tail 0.10 m short of it,
                        # all on the tile, if that still clears the cloth. E tr960 t1 / tr805 t1:
                        # cut to 0.91 m over trial 1's blocks past curtain 4, rolled 22
                        on_ = tile_far - half - 0.10
                        if on_ >= along + half + 0.1:
                            self.get_logger().info(
                                f'curtain {o.id}: the outline cut {cap:.2f} m would straddle the '
                                f'tile\'s far edge ({tile_far:.2f} m): {on_:.2f} m, on the tile')
                            cap = on_
                    if cap < total:
                        self.get_logger().info(f'curtain {o.id}: the course outline {t_out:.2f} m '
                                               f'ahead: crossing {cap:.2f} m, not {total:.2f}')
                        total = cap
                        self.curtain_capped = True
            if tile_far is not None and robot is not None and \
                    abs(total - tile_far) < self.config.robot_length / 2 + 0.10:
                # any cut (wall or outline) ending with the body across the tile's far edge: on
                # the tile instead, tail 0.10 m short of it, if that clears the cloth. F tr1603
                # t1: "crossing 0.89 m after the approach" stopped astride the blocks' edge,
                # tilt 26
                ex2, ey2, _ = pose_xyyaw(o.entry_pose)
                al2 = math.cos(robot[2]) * (ex2 - robot[0]) + math.sin(robot[2]) * (ey2 - robot[1])
                on2 = tile_far - self.config.robot_length / 2 - 0.10
                if on2 >= al2 + self.config.robot_length / 2 + 0.1 and on2 < total:
                    self.get_logger().info(f'curtain {o.id}: {total:.2f} m would straddle the '
                                           f'tile\'s far edge ({tile_far:.2f} m): {on2:.2f} m, '
                                           'on the tile')
                    total = on2
            total = max(total - ap_, 0.3)
            self.get_logger().info(f'curtain {o.id}: maybe a box tile behind it, crossing '
                                   f'{total:.2f} m in {gait} at {STEPUP_SPEED:.2f} m/s'
                                   + (f' after the {ap_:.2f} m approach' if ap_ > 0.01 else ''))
            return [Segment(gait, total, min(STEPUP_SPEED, min(seg.speed for seg in plan)))]
        if is_step_up(o.entry_step_height, o.type):
            # a box tile: the whole crossing stays in the step-up gait at its speed. "cells back
            # to back, crossing all in rug_h_step" fell at the troughs box's 20 cm edge 0.4 s in
            # (3x5_real trial 1 on 57e2be8)
            return plan
        if t is not None and t.push_through:
            if not tight or all(seg.gait == gait for seg in plan):
                return plan
            # the challenge course: the curtain hangs mid-cell, so the front feet reach the
            # next cell (often terrain, 4-10 cm up) before the tail clears the cloth. Three of
            # 20 fresh seeds fell there in flat_slow (round 4 check): cross it in the walk gait
            total = sum(seg.distance for seg in plan)
            self.get_logger().info(f'{o.type} {o.id}: walking terrain on both sides, crossing '
                                   f'{total:.2f} m in {gait}')
            return [Segment(gait, total, min(seg.speed for seg in plan))]
        # walking in that gait anyway (a course that is mostly terrain): cross in it too. The
        # crossing runs ~0.6 m past the cell, onto whatever is next; in General gait that was
        # 15 cm blocks behind hurdles (Gazebo batch E, seed 5000: fell).
        if o.type == 'stairs' or (o.depth < self.p['multi_cell_depth'] and not tight):
            return plan
        if all(seg.gait == gait for seg in plan):
            return plan
        total = sum(seg.distance for seg in plan)
        self.get_logger().info(f'obstacle {o.id} is {o.depth:.2f} m deep: cells back to back, '
                               f'crossing all {total:.2f} m in {gait}')
        return [Segment(gait, total, min(self.p['multi_cell_speed'],
                                         min(seg.speed for seg in plan)))]

    def next_on_line(self, o, start, done, skip):
        """An uncrossed track whose entry is on the crossing line, between the obstacle just
        crossed and just past the front feet: the next cell back to back."""
        if start is None or self.obstacles is None:
            return None, 0.0
        c, s_ = math.cos(start[2]), math.sin(start[2])
        nose = done + self.config.robot_length / 2 + 0.10
        for t in self.obstacles.obstacles:
            if t.id == o.id or t.crossed or t.id in skip:
                continue
            tx, ty, tyaw = pose_xyyaw(t.entry_pose)
            along = c * (tx - start[0]) + s_ * (ty - start[1])
            lat = -s_ * (tx - start[0]) + c * (ty - start[1])
            if self.p['cross_standoff'] + 0.3 < along <= nose and abs(lat) < 0.45 and \
                    abs(wrap_angle(tyaw - start[2])) < math.radians(30):
                return t, along
        return None, 0.0

    def chain_on(self, o, start, done, gh):
        skip = set()
        for _ in range(int(self.p['chain_max'])):
            t, along = self.next_on_line(o, start, done, skip)
            if t is None:
                return
            skip.add(t.id)
            ty = self.config.type_by_name(t.type)
            depth = ty.extent(t.depth) if ty is not None else max(t.depth, 1.1)
            more = along + depth + self.config.robot_length / 2 + \
                (ty.exit_margin if ty is not None else 0.3) - done
            plan = self.config.plan(t.type, t.depth, t.entry_step_height, 0.0)
            gait = plan[0].gait if plan else self.p['multi_cell_gait']
            if (gait == self.config.flat_gait or not plan or
                    self.p['walk_gait'] == self.p['multi_cell_gait']) and \
                    not is_step_up(t.entry_step_height, t.type):
                gait = self.p['multi_cell_gait']
            if BOX_TILES and t.type != 'stairs':
                # a tile chained onto under LITE3_BOX_TILES may be a 20 cm box (any label):
                # its step-up gait at its speed. B real_703h chained into unknown 13 in
                # rug_h_step and dropped a 20 cm edge (limit 16 cm)
                gait = step_up_gait('rug_h_step', BOX_STEP, 'terrain')
                plan = [Segment(gait, 0.0, min([STEPUP_SPEED] + [seg.speed for seg in plan]))]
            if more <= 0.05:
                continue
            robot = self.robot(self.p['global_frame'])
            full = more
            if self.map is not None and robot is not None and self.p['wall_clearance'] >= 0:
                free = free_distance(Grid.from_msg(self.map), *robot, skip=0.3)
                room = free - self.config.robot_length / 2 - self.p['wall_clearance']
                if room < more:
                    self.get_logger().info(f'wall {free:.2f} m ahead: chain {room:.2f} m '
                                           f'instead of {more:.2f} m')
                    more = room
                if more <= 0.10:
                    return
            self.get_logger().info(f'{t.type} {t.id} starts right after (at {along:.2f} m): '
                                   f'carrying on {more:.2f} m in {gait}')
            if gait != self.current_gait:
                self.switch_gait(gait, gh)
            speed = min(seg.speed for seg in plan) if plan else self.p['multi_cell_speed']
            try:
                self.drive_straight(more, speed, gh, 'CROSS:chain',
                                    more / max(speed, 0.02) * self.p['cross_timeout_factor']
                                    + self.p['cross_timeout_extra']
                                    + self.climb_extra(gait, speed), True)
            except Retryable as e:
                # the obstacle we came for is crossed; don't back out over the cells behind
                self.get_logger().warn(f'chain stopped: {e}; staying put')
                return
            if more < full - 0.15 and (t.type == 'curtain' or more < 0.5 * full):
                # cut short by a wall: not over it. 540 r388/r392 A chained 0.17-0.22 m onto
                # curtain 1 (the cloth on the map is the "wall") and marked it crossed; the
                # mission never came back to the real curtain. r396 A: the same track typed
                # terrain_cell at the time (22 curtain votes), 0.17 of 1.64 m, marked crossed
                self.get_logger().info(f'{t.type} {t.id}: chain cut short ({more:.2f} of '
                                       f'{full:.2f} m), not marked crossed')
                return
            self.crossed_pub.publish(UInt32(data=t.id))
            done += more

    def attempt(self, o, gh, attempt):
        """One try: Nav2, square up, approach, cross, switch back. Returns the final track."""
        p = self.p
        if o.type == 'curtain':
            # a curtain goes either way: line up on the side the dog is on. Real dog 26 Nov
            # launch_20261127-041822: curtain 2's line-up on the far (M) side, Nav2 failed 3/3
            # from the R side, "giving up on curtain 2", curtain never crossed
            r_ = self.robot(p['global_frame'])
            raw = next((t for t in (self.obstacles.obstacles if self.obstacles else [])
                        if t.id == o.id), None)
            if r_ is not None and raw is not None:
                ex_, ey_, eyaw_ = pose_xyyaw(raw.entry_pose)
                al_ = math.cos(eyaw_) * (r_[0] - ex_) + math.sin(eyaw_) * (r_[1] - ey_)
                lt_ = -math.sin(eyaw_) * (r_[0] - ex_) + math.cos(eyaw_) * (r_[1] - ey_)
                fl_ = self.__dict__.setdefault('curtain_flip', set())
                was_ = raw.id in fl_
                # only with the dog in the curtain's own line (0.5 m sideways at most): J tr712
                # stood a row away, 0.28 m past the cloth's x, flipped onto the side with no way
                # in, 'gave up after 1 attempts' every time, never left the start row
                if abs(lt_) > 0.5:
                    pass
                elif al_ > 0.15:
                    fl_.add(raw.id)
                elif al_ < -0.15:
                    fl_.discard(raw.id)
                if (raw.id in fl_) != was_:
                    self.get_logger().info(f'curtain {raw.id}: the dog is on its other side '
                                           f'({al_:+.2f} m): lining up from this side'
                                           if raw.id in fl_ else
                                           f'curtain {raw.id}: lining up from its tracked side')
                o = self.track_by_id(o.id) or o
        self.cross_type = o.type
        lean = math.degrees(max(abs(self.tilt[0]), abs(self.tilt[1])))
        if lean >= 18.0 and o.type != 'stairs':
            # half over a box edge (steeper than any ramp face): the pre-stage leg and the
            # square-up turn from there fell at 34 deg (R5 A tr137 t2, terrain_triangles 20:
            # tilt 25, square-up turning 73 deg). Level off first (the mission's frozen moves)
            raise Aborted(f'{o.type} {o.id}: leaning {lean:.0f} deg (half over an edge): not '
                          'starting a crossing from here')
        self.stepup = is_step_up(getattr(o, 'entry_step_height', 0.0), self.plan_type(o)) or \
            (BOX_TILES and o.type == 'curtain')
        self.planned_type = o.type
        self.planned_gaits = {'rug_h_step'}
        # 0. A terrain cell whose TERRAIN_START (terrain.py) picks its own start pose (near the
        # inner wall, pre-angled for a corner): walk there and let TERRAIN cross from there, no
        # square-up. The default returns None and everything below runs as before.
        from .terrain import TERRAIN_TYPES
        if o.type in TERRAIN_TYPES:
            done = self.terrain_own_start(o, gh)
            if done is not None:
                return done
        # 1. Nav2 to the pre-stage pose, backing off if Nav2 refuses it.
        self.set_state('NAV_TO_PRESTAGE', gh)
        first = self.fitted_standoff(o)
        o2 = self.side_room_nudge(o, first)
        if o2 is not o:
            o = o2
            first = self.fitted_standoff(o)
        pf_ = self.__dict__.setdefault('prestage_fail_n', {})
        if pf_.get(o.id, 0) == 2:
            # two goals in a row "could not reach the pre-stage pose": one try from 0.3 m
            # further back along the approach line (the retries only come closer), then as
            # before. L1490/L1472/B1492: curtain 4's spot (1.42-1.59,3.57), 0.43 m from a
            # wall, failed 7-14 times
            first += 0.3
            self.get_logger().info(f'{o.type} {o.id}: pre-stage failed twice: one try from '
                                   f'{first:.2f} m back')
        self.standoff = first
        ok = False
        # already in line in front of it (the next cell of a run, just stepped off the last
        # one): no Nav2. Its goal behind the dog sits on the cell just crossed, which the
        # costmap blocks: 60 s timeouts and a back-off per cell (challenge course 0, 2026-11-10)
        robot = self.robot(p['global_frame'])
        ex, ey, eyaw = self.staging_pose(o, 0.0)
        if robot is not None:
            c, s_ = math.cos(eyaw), math.sin(eyaw)
            along = c * (ex - robot[0]) + s_ * (ey - robot[1])
            lat = -s_ * (ex - robot[0]) + c * (ey - robot[1])
            off = abs(math.atan2(math.sin(eyaw - robot[2]), math.cos(eyaw - robot[2])))
            t = self.config.type_by_name(o.type)
            # Nearer than the crossing standoff is fine too: square-up backs off the few cm.
            # Nav2 to the 0.85 m spot from 0.3 m in front of the face, in the start cell with its
            # back wall 0.33 m behind, ate the whole run (3x6 seed 104). A curtain is pushed
            # through from wherever the dog stands.
            push = t is not None and t.push_through
            # a curtain from closer in or a little off its axis too: its 0.9 m gap takes the
            # dog 0.3 m off centre, and its line-up spot is often on the terrain cell behind
            # ("pre-stage pose 0.52 m behind: too far to back up blind", then two Nav2 tries
            # and a 60 s timeout, 4x6b round 52 seed 501)
            # Only when it already faces the cloth: turned on the spot from 90 deg off, it
            # stopped 45 deg short and square-up waited out the minute (round 53, the fixed course)
            wide = push and off < math.radians(30)
            lo, lat_max = (0.0, 0.35) if wide else (0.15, 0.25)
            cramped = False
            if off >= math.radians(30) and self.map is not None:
                # room to turn round: the spot turn 0.4 m off the bottom wall hit it (4x6c
                # round 108, the fixed course curtain)
                g = Grid.from_msg(self.map)
                cramped = min(free_distance(g, robot[0], robot[1], k * math.pi / 6, skip=0.0,
                                            max_range=1.0, half_width=0.05)
                              for k in range(12)) < self.config.robot_length / 2 + 0.05
            if lo <= along <= first + 0.6 and abs(lat) < lat_max and not cramped:
                if off >= math.radians(30):
                    # in line but side-on: the next cell is round a 90 deg corner from a 1 m
                    # cell (4x5 round 20 seed 309: start cell, Nav2 and the direct drive both
                    # failed and the run never left it). Turn on the spot to face it.
                    self.get_logger().info(f'{along:.2f} m in front of it but {math.degrees(off):.0f}'
                                           ' deg off: turning on the spot to face it')
                    self.turn_to(eyaw, gh)
                if BOX_TILES and not BOX_TO_BOX and o.type == 'curtain' and self.on_box() and \
                        self.tile_beyond(o, robot):
                    # from a box top through the cloth onto another tile is box to box (caven's
                    # open question): E real_710l lined up on the blocks box, crossed curtain 2
                    # onto the pipe tile and fell at 33 deg 2 s in
                    raise Retryable('on a box tile: no Nav2 leg to the pre-stage pose from '
                                    'here (a tile beyond the curtain: not box to box)', 0.0)
                self.get_logger().info(f'already in line {along:.2f} m in front of it: no Nav2')
                self.standoff = max(along, 0.2 if push else p['cross_standoff'])
                ok = True
                back = 0.90 - along
                if not push and back > 0.05 and self.tall_track(o) and self.map is not None:
                    # tall (the stairs, 0.40 m+): the LiDAR loses a 0.7 m step unit from 0.5 m
                    # (real dog 26 Nov stairs2/3): back straight off to 0.9 m when the map has
                    # the room behind
                    r_ = self.robot(p['global_frame'])
                    half = self.config.robot_length / 2
                    room = free_distance(Grid.from_msg(self.map), r_[0], r_[1], r_[2] + math.pi,
                                         skip=0.1, max_range=half + back + 0.3,
                                         half_width=0.15) if r_ is not None else 0.0
                    back = min(back, room - half - 0.10)
                    if back > 0.05:
                        self.get_logger().info(f'{o.type} {o.id} tall (h {o.max_height:.2f}): '
                                               f'backing {back:.2f} m to line up 0.9 m out')
                        try:
                            self.drive_straight(back, p['backout_speed'], gh, 'BACK_OFF',
                                                back / p['backout_speed'] * 3 + 5, True,
                                                reverse=True)
                        except Retryable as e:
                            self.get_logger().warn(f'back-off for the line-up: {e}')
                        self.standoff = max(self.standoff, along + self.last_along)
            elif first + 0.6 < along <= p['direct_max'] + first and abs(lat) < 0.25 \
                    and self.map is not None:
                # further back but on its axis, with a low terrain cell (gravel) between: the
                # costmap blocks that cell, so Nav2 can't plan to the spot just past it and two
                # 35 s tries ate the mission's minute (4x6 round 30 seed 405, curtain two cells
                # from the start). SLAM has the line clear: face it and walk up.
                free = free_distance(Grid.from_msg(self.map), robot[0], robot[1], eyaw,
                                     skip=0.3, max_range=along + 0.3, half_width=0.2)
                go = along - first
                if free >= go + self.config.robot_length / 2 and \
                        self.unseen_on_line(robot[0], robot[1], eyaw, go) <= 1 and \
                        not self.direct_failed_here(o.id, robot):
                    self.get_logger().warn(f'on its axis {along:.2f} m out, SLAM clear: '
                                           f'walking the {go:.2f} m to the line-up spot')
                    self.set_state('DIRECT', gh)
                    if off >= math.radians(5):
                        self.turn_to(eyaw, gh)
                    now = self.robot(p['global_frame'])
                    if now is None or abs(wrap_angle(eyaw - now[2])) > math.radians(15):
                        # the turn didn't happen (wall at the tail in the start cell): driving
                        # on would walk into the side wall (4x6 round 40 seed 405, 0 deg turned
                        # all run, "stalled at 0.00 m")
                        self.get_logger().warn('could not turn onto its axis: leaving it to Nav2')
                        self.direct_failed(o.id, robot)
                        go = None
                    try:
                        if go is None:
                            raise Retryable('no turn')
                        v = min(p['approach_speed'], self.box_prep(gh, 'line-up walk') or 9.0)
                        self.drive_straight(go, v, gh, 'DIRECT', go / v * 3 + 5, False)
                        ok = True
                    except Retryable as e:
                        self.get_logger().warn(f'walk to the line-up spot stopped: {e}')
                        if go is not None:
                            self.direct_failed(o.id, robot)
                        o = self.track_by_id(o.id) or o
        if not ok and robot is not None:
            # under a metre to go: drive it ourselves first. Three Nav2 tries took 41 s for
            # 0.47 m in front of a curtain and the mission's 60 s ran out squaring up (5x6 seed
            # 230): Nav2 refuses goals in a tight cell's inflation.
            sx, sy, _ = self.staging_pose(o, first)
            if math.hypot(sx - robot[0], sy - robot[1]) < 0.8 and \
                    self.direct_approach(o, gh, first):
                ok = True
        if not ok and BOX_TILES and self.on_box():
            # on a box tile: Nav2 sets off at a slant and turns as it goes, off a 20 cm edge
            # (3x5_real A tr16 t1, every trial-1 fall at (1.56,2.16): just up on terrain_cell 1,
            # the Nav2 leg to triangles 6's pre-stage pose fell at 38 deg). Back to the mission,
            # which walks off square first
            raise Retryable('on a box tile: no Nav2 leg to the pre-stage pose from here '
                            f'({getattr(self, "box_why", "")})', 0.0)
        if not ok and self.grid is not None and o.type not in ('stairs', 'curtain'):
            # the line-up spot outside the course outline: a track seen through the exit gap
            # or on an outer wall, or faced the wrong way. B tr107 t2: triangles 21 pre-stage
            # (0.51,5.95), the outline at y 5.10, unreachable
            (gx, gy, gyaw), (xmin, xmax, ymin, ymax), _ = self.grid
            spx, spy, _ = self.staging_pose(o, first)
            u = math.cos(gyaw) * (spx - gx) + math.sin(gyaw) * (spy - gy)
            v = -math.sin(gyaw) * (spx - gx) + math.cos(gyaw) * (spy - gy)
            out = max(xmin - u, u - xmax, ymin - v, v - ymax)
            if out > 0.15:
                raise Aborted(f'{o.type} {o.id}: line-up spot ({spx:.2f},{spy:.2f}) {out:.2f} m '
                              'outside the course')
        if not ok and BOX_TILES and BOX_TO_BOX:
            # the line-up spot sits on the next tile (tiles back to back): Nav2 never plans onto
            # a tile (C12), so its tries only burn time. Back to the mission, which walks onto
            # that tile square on; from there the box-top line-up takes over. B tr95 t1 (trial
            # 1): 3 of 4 unreachable pre-stage poses were on a neighbouring tile
            sp = self.staging_pose(o, first)
            on_t = self.standing_on(sp)
            if on_t is not None and on_t.type != 'stairs' and \
                    max(float(on_t.face_width), float(on_t.depth)) > 1.3:
                on_t = None     # more than a cell: no tile (F tr1520, triangles 26 w 2.19)
            if on_t is not None:
                # on its measured footprint only, not the type's full extent less half a body
                # (A tr104 t1: curtain 9 refused 12 times, its spot 0.75 m past the entry of
                # triangles 3, d 0.49; never tried)
                tx_, ty_, tyaw_ = pose_xyyaw(on_t.entry_pose)
                a_ = math.cos(tyaw_) * (sp[0] - tx_) + math.sin(tyaw_) * (sp[1] - ty_)
                b_ = -math.sin(tyaw_) * (sp[0] - tx_) + math.cos(tyaw_) * (sp[1] - ty_)
                if not (0.0 <= a_ <= float(on_t.depth) + 0.1 and
                        abs(b_) < on_t.face_width / 2):
                    on_t = None
            if on_t is not None and on_t.id in getattr(self, 'written_off', set()) and \
                    a_ < 0.3:
                # within 0.3 m of a written-off track's face: the wall itself. E tr383 t1:
                # "line-up spot (1.85,0.41) on triangles 10, written off as a wall ... lining
                # up anyway" x12, Nav2 pressing into that wall, 15 body hits
                raise Aborted(f'line-up spot ({sp[0]:.2f},{sp[1]:.2f}) {a_:.2f} m past the face '
                              f'of {on_t.type} {on_t.id}, written off as a wall: pre-stage pose '
                              'in a wall')
            if on_t is not None and on_t.id in getattr(self, 'written_off', set()):
                # written off by the mission as a wall (2+ crossings with no rise): not a tile
                # to get onto first (I tr308 t1: phantom triangles 11 refused 3 other crossings)
                self.get_logger().info(f'line-up spot ({sp[0]:.2f},{sp[1]:.2f}) on {on_t.type} '
                                       f'{on_t.id}, written off as a wall: not a tile, lining '
                                       'up anyway')
                on_t = None
            tf_n = self.__dict__.setdefault('tile_first_n', {})
            if on_t is not None and MUSTDO_FIRST and o.type in ('curtain', 'stairs') and \
                    on_t.id != o.id:
                self.get_logger().info(f'line-up spot ({sp[0]:.2f},{sp[1]:.2f}) on {on_t.type} '
                                       f'{on_t.id}: lining up anyway (the {o.type}, real dog)')
                on_t = None
            if on_t is not None and on_t.id != o.id and on_t.type != 'stairs' and \
                    o.type in ('curtain', 'stairs') and tf_n.get(o.id, 0) >= 2:
                # (the stairs too: H tr1651, triangles 19 vetoed stairs 20 nine times)
                # the curtain is a must-do: after two "onto that tile first" refusals nothing
                # got the dog onto it (real dog 26 Nov launch_20261127-041822, curtain 24 given
                # up): line up anyway, Nav2 reaches the spot if the tile is a phantom on floor
                self.get_logger().info(f'line-up spot ({sp[0]:.2f},{sp[1]:.2f}) on {on_t.type} '
                                       f'{on_t.id}, refused twice already: lining up anyway '
                                       f'(the {o.type})')
                on_t = None
            if on_t is not None and on_t.id != o.id and on_t.type != 'stairs':
                tf_n[o.id] = tf_n.get(o.id, 0) + 1
                raise Retryable(f'line-up spot ({sp[0]:.2f},{sp[1]:.2f}) on {on_t.type} '
                                f'{on_t.id}: onto that tile first', 0.0)
        if not ok and self.map is not None:
            # the line-up spot inside a wall on the map (0.00 m of room all four ways): no
            # Nav2 leg to it. L tr1472 curtain 21 (1.72,3.11), L tr1511 curtain 26 (1.66,3.16)
            sx_, sy_, syaw_ = self.staging_pose(o, first)
            g_ = Grid.from_msg(self.map)
            if not (MUSTDO_FIRST and o.type in ('curtain', 'stairs')) and \
                    all(free_distance(g_, sx_, sy_, syaw_ + k * math.pi / 2, skip=0.0,
                                      max_range=1.0, half_width=0.05) <= 0.0 for k in range(4)):
                pf_[o.id] = pf_.get(o.id, 0) + 1
                raise Retryable(f'{o.type} {o.id}: pre-stage pose ({sx_:.2f},{sy_:.2f}) in a wall '
                                'on the map: Nav2 could not reach the pre-stage pose')
        tried_direct = False
        must = o.type in ('stairs', 'curtain')
        for i in range(0 if ok else p['nav_retries'] + 1):
            if i and time.monotonic() - self.t_goal > p['cross_budget']:
                break
            if i and not must:
                # a terrain cell: one Nav2 try and the straight drive, then back to the mission
                # to explore elsewhere. The second 25 s try failed the same way and the
                # mission's 60 s ran out with "no result" (4x6b round 80: 504 four times, 507,
                # 508)
                break
            if i and BOX_TILES and self.on_box():
                # the first Nav2 try (its recoveries back up and spin) left the dog on a box
                # tile: no second leg from there (local trial 1 on a1b125e: curtain 18, try 2
                # set off from tile (1,1) and fell at 38 deg)
                raise Retryable('on a box tile: no Nav2 leg to the pre-stage pose from here '
                            f'({getattr(self, "box_why", "")})', 0.0)
            standoff = max(first + i * p['nav_retry_backoff'], p['cross_standoff'] + 0.05)
            t_nav = time.monotonic()
            ok = self.navigate(self.staging_pose(o, standoff), gh)
            if ok:
                self.standoff = standoff      # square up and approach from where Nav2 got to
                break
            if time.monotonic() - t_nav < 6.0:
                # refused within seconds: the dog's own footprint sits in lethal cost (a ghost
                # of the cell it just stepped off). Nine such tries in a row on the stairs, 1-4
                # s each, every one "3 recoveries" (4x6b round 85 seed 501)
                self.clear_local_costmap()
            self.get_logger().warn(f'Nav2 failed (try {i + 1}/{p["nav_retries"] + 1}), '
                                   'backing off')
            o = self.track_by_id(o.id) or o
            if i == 0 and not tried_direct:
                # the straight drive before the second Nav2 try: the mission's 60 s ran out
                # during try 2 and the direct drive after the loop never ran (4x6 round 31
                # seed 403, a terrain cell next to the start)
                tried_direct = True
                if self.direct_approach(o, gh, first):
                    ok = True
                    break
                if must and time.monotonic() - t_nav > 15.0:
                    # a full Nav2 timeout and no straight drive: hand back to the mission,
                    # which walks its SLAM-map route to the spot and tries again. The second
                    # 25 s try failed the same way and ran the mission's minute out (4x6c
                    # round 98: the curtains on 512 and 518, both crossed after the route)
                    break
        if not ok and not tried_direct and self.direct_approach(o, gh, first):
            ok = True               # self.standoff: where direct_approach lined up
        if not ok:
            # where it was, for the logs: on a tile (C12: never Nav2-passable), in a wall?
            # E real_718r1 / trial 1: "pre-stage unreachable" x40 with no way to tell why
            sx_, sy_, syaw_ = self.staging_pose(o, first)
            on_t = self.standing_on((sx_, sy_, syaw_))
            room_ = None
            if self.map is not None:
                g_ = Grid.from_msg(self.map)
                rooms_ = [free_distance(g_, sx_, sy_, syaw_ + k * math.pi / 2, skip=0.0,
                                        max_range=1.0, half_width=0.05) for k in range(4)]
                room_ = min(rooms_)
            self.get_logger().warn(
                f'{o.type} {o.id}: pre-stage pose ({sx_:.2f},{sy_:.2f}) yaw '
                f'{math.degrees(syaw_):.0f}: '
                f'{"on " + on_t.type + " " + str(on_t.id) if on_t is not None else "no tile"}, '
                f'nearest wall {room_ if room_ is None else f"{room_:.2f} m"}'
                + ('' if room_ is None else
                   ' (ahead/left/behind/right ' + '/'.join(f'{r:.2f}' for r in rooms_) + ')'))
            pf_[o.id] = pf_.get(o.id, 0) + 1
            raise Retryable('Nav2 could not reach the pre-stage pose')
        self.to_flat(gh)        # left in a rough gait on a cell earlier; now on the floor?

        # 2. Square up on the live track. SLAM is paused from here until the dog is back on the
        # floor: a map -> odom correction in the middle of the square-up moved the robot against
        # the (averaged) obstacle track and left it up to 13 cm off the approach spot in Gazebo,
        # and tilted scans on the obstacle would draw false walls.
        # (curtains too: with SLAM on through the cloth the map jumped 1 m / 20 deg mid-crossing,
        # round 145; the narrower SLAM search window keeps the catch-up after it small)
        self.slam_pause(True)
        self.set_state('SQUARE_UP', gh)
        o = self.square_up(o.id, gh)
        if o.type == 'curtain' and getattr(self, 'planned_type', '') == 'curtain':
            self.curtain_check(o, gh)
        elif o.type != 'curtain':
            o = self.stairs_check(o, gh) or o
        # The plan uses the depth seen from close up, which is the most accurate.
        self.planned_type = o.type      # what it was crossed as, for the result
        plan = self.config.plan(self.plan_type(o), o.depth, o.entry_step_height,
                                p['cross_standoff'])
        if not plan:
            raise Retryable(f'no crossing plan for type {o.type} seen close up '
                            f'(step {o.entry_step_height:.2f} m)')

        plan = self.multi_cell(o, plan)
        self.planned_gaits = {getattr(seg, 'gait', '') for seg in plan}
        if attempt >= 2 and o.type != 'curtain':
            plan = self.vary_retry(o, plan, attempt, gh)
        if self.stepup and plan and plan[0].gait != self.current_gait:
            # a box tile (or a curtain with one behind it): in the step-up gait standing still,
            # before the approach. The approach ran in the H-Step of SWITCH_GAIT and fell at
            # the pipe box's edge behind the cloth (3x5_real trial 2 on acf0ea8)
            self.switch_gait(plan[0].gait, gh)

        # 3. Straight in to the crossing start.
        approach = self.standoff - p['cross_standoff']
        if approach > 0.01 and getattr(self, 'square_blind', False) and self.map is not None:
            # lined up on where a track was last seen: check the walk in on the map first. A
            # merged cell squared up blind 0.65 m out walked into the wall 1.3 s into the
            # approach, twice, 60 s and 2 collisions (4x6c round 116 seed 510)
            g = self.robot(p['global_frame'])
            if g is not None:
                half = self.config.robot_length / 2
                free = free_distance(Grid.from_msg(self.map), *g, skip=0.2,
                                     max_range=half + approach + 0.3, half_width=0.15)
                checked_ = o.type == 'stairs' and (
                    o.id in self.__dict__.get('depth_posed', ()) or self.vlm_stairs(o) or
                    o.id in self.__dict__.get('stairs_retyped', ()))
                if checked_ and free < half + approach + 0.05:
                    # the "wall" is the stairs' riser (real dog stairs6, 0.60 m ahead with
                    # STAIRS_CHECK yes and DEPTH_STAIRS 4/4): walk in to it, not refused
                    approach = max(0.0, min(approach, free - half - 0.05))
                    self.get_logger().info(f'stairs {o.id} checked: the wall {free - half:.2f} m '
                                           f'ahead is their riser: approach {approach:.2f} m')
                elif free < half + approach + 0.05 and not self.curtain_at(g, free):
                    raise Retryable(f'{o.type} {o.id} not in view and a wall '
                                    f'{free - half:.2f} m ahead: not walking in blind')
        if approach > 0.01:
            v = min(p['approach_speed'], STEPUP_SPEED) if self.stepup else p['approach_speed']
            # (+30 s for a box: the climb can start in the approach. 3x5_real E tr15 t1 timed
            # out "after 0.00 of 0.06 m" twice at the start box and never left the start cell)
            # (the stairs with the AI gait on: a pitch stop in the approach, never a climb in
            # H-Step before STAIRS:AI_ENTER)
            self.stairs_approach_guard = o.type == 'stairs' and bool(p.get('stairs_ai', False))
            self.drive_straight(approach, v, gh, 'APPROACH',
                                approach / v * 3 + 5 + (30.0 if self.stepup else 0.0), False)
            self.stairs_approach_guard = False
        self.set_state('SETTLE', gh)
        self.hold(p['settle_time'], gh)
        plan = self.cap_at_wall(o, plan)

        # 4. Cross, one segment per gait. The stairs go through STAIRS (stairs.py), which a
        # teammate can replace; its default runs this same plan (docs/STAIRS_FUNCTION.md)
        start = self.robot(p['global_frame'])
        total = sum(seg.distance for seg in plan)
        if o.type == 'stairs' or (p.get('stairs_ai', False) and (
                self.stairs_shaped_step(o) or self.vlm_stairs(o))):
            # (stairs-shaped under another label: the AI stairs too, caven 2026-11-25 card
            # "Yes, AI when stairs-shaped"; with stairs_ai off it runs the same H-Step plan)
            from .stairs import STAIRS, StairsRun
            STAIRS(StairsRun(self, gh, o, plan))
        elif o.type == 'curtain':
            # CURTAIN (curtain.py); its default runs this same plan (docs/CURTAIN_FUNCTION.md)
            from .curtain import CURTAIN, CurtainRun
            CURTAIN(CurtainRun(self, gh, o, plan))
        elif o.type in TERRAIN_TYPES:
            # TERRAIN (terrain.py), squared up as usual; its default runs this same plan
            self.run_terrain(o, plan, gh)
        else:
            self.run_plan(o, plan, gh)

        # 4b. Another cell straight on (back to back): keep going, don't stop on it in flat gait.
        # Never after the stairs: past them is the final cell (real dog 26 Nov
        # launch_20261127-032919: off the AI stairs, "unknown 13 starts right after: carrying
        # on 1.61 m", walked out of the arena past the final cell, no drone)
        if not (o.type == 'stairs' or (p.get('stairs_ai', False) and (
                self.stairs_shaped_step(o) or self.vlm_stairs(o)))):
            self.chain_on(o, start, total, gh)
        else:
            self.get_logger().info('stairs crossed: no chain onto a track past them')

        # 5. Back to flat ground gait.
        self.set_state('SETTLE', gh)
        self.hold(p['settle_time'], gh)
        self.to_flat(gh)
        self.slam_pause(False)
        self.clear_local_costmap()
        return o

    def curtain_check(self, o, gh):
        """CURTAIN_CHECK once per curtain spot, standing still at the line-up spot. A "no"
        gives this curtain up for good (Aborted); "yes" or "can't tell" crosses."""
        from .curtain import CURTAIN_CHECK, CurtainView
        x, y, _ = self.staging_pose(o, 0.0)
        key = (round(x * 2) / 2, round(y * 2) / 2)
        # a "no, no" is asked once more on a later try (60 s on): two wrong answers lost
        # 541's real curtain for the whole run, the later try reusing them (r286 laptop)
        old = self.curtain_verdicts.get(key, 0)
        asked = getattr(self, 'curtain_asked', {})
        self.curtain_asked = asked
        if old is False and key in asked and asked[key][1] < 2 and \
                time.monotonic() - asked[key][0] > 60.0:
            self.get_logger().info(f'CURTAIN_CHECK: curtain {o.id} was a "no" '
                                   f'{time.monotonic() - asked[key][0]:.0f} s ago: asking again')
            del self.curtain_verdicts[key]
        if key not in self.curtain_verdicts:
            n = asked.get(key, (0.0, 0))[1]
            asked[key] = (time.monotonic(), n + 1)
            self.set_state('CURTAIN_CHECK', gh)
            self.send_vel()
            try:
                v = CURTAIN_CHECK(CurtainView(self, o))
            except Aborted:
                raise
            except Exception as e:      # a bug in the check: the LiDAR verdict stands
                self.get_logger().error(f'CURTAIN_CHECK failed: {e!r}; crossing on LiDAR')
                v = None
            self.curtain_verdicts[key] = v
        v = self.curtain_verdicts[key]
        if v is False:
            # NOT_PASSABLE: the mission drops it at once
            raise Aborted(f'CURTAIN_CHECK: curtain {o.id} at ({x:.1f},{y:.1f}) is not a '
                          f'curtain: {NOT_PASSABLE}')
        self.get_logger().info(f'CURTAIN_CHECK: curtain {o.id} '
                               + ('confirmed' if v else 'not checked: crossing on LiDAR'))
        if v:
            self.__dict__.setdefault('curtain_said_yes', set()).add(o.id)

    def run_terrain(self, o, plan, gh, start=None):
        """Hand the crossing to TERRAIN (terrain.py, docs/TERRAIN_FUNCTION.md). A bug in it
        (anything but Retryable/Aborted) gives up on this cell rather than killing the node."""
        from .terrain import TERRAIN, TerrainCell, TerrainRun
        try:
            side = TerrainCell(self, o).exit_side()
        except Exception:               # the map read is only a hint
            side = None
        try:
            TERRAIN(TerrainRun(self, gh, o, plan, start=start, exit_side=side))
        except Aborted:
            raise
        except Exception as e:
            self.send_vel()
            raise Aborted(f'TERRAIN failed on {o.type} {o.id}: {e!r}')

    def terrain_own_start(self, o, gh):
        """TERRAIN_START's own start pose: walk there with Nav2 and cross with TERRAIN. None
        (and nothing done) when it wants the usual square-up, or Nav2 can't get there."""
        from .terrain import TERRAIN_START, TerrainCell
        p = self.p
        try:
            pose = TERRAIN_START(TerrainCell(self, o))
        except Exception as e:
            self.get_logger().error(f'TERRAIN_START failed on {o.type} {o.id}: {e!r}; '
                                    'squaring up as usual')
            return None
        if pose is None:
            return None
        x, y, yaw = (float(v) for v in pose)
        self.get_logger().info(f'TERRAIN_START: own start ({x:.2f}, {y:.2f}, '
                               f'{math.degrees(yaw):.0f} deg) for {o.type} {o.id}')
        self.set_state('NAV_TO_TERRAIN_START', gh)
        if not self.navigate((x, y, yaw), gh):
            self.get_logger().warn('Nav2 could not reach the TERRAIN_START pose: squaring up '
                                   'as usual')
            return None
        self.turn_to(yaw, gh)
        self.to_flat(gh)
        self.slam_pause(True)
        o = self.track_by_id(o.id) or o
        plan = self.config.plan(self.plan_type(o), o.depth, o.entry_step_height,
                                p['cross_standoff'])
        if not plan:
            raise Retryable(f'no crossing plan for type {o.type} (step '
                            f'{o.entry_step_height:.2f} m)')
        plan = self.multi_cell(o, plan)
        self.planned_type = o.type
        self.planned_gaits = {getattr(seg, 'gait', '') for seg in plan}
        self.set_state('SETTLE', gh)
        self.hold(p['settle_time'], gh)
        plan = self.cap_at_wall(o, plan)    # the far wall of a corner cell, along the start yaw
        # under LITE3_BOX_TILES the nose check skips the tile's own full cell: a box tile is a
        # whole 1.02 m cell, and its far frame or ribs read as "a wall 0.05 m off the nose"
        # (E tr311 t1: troughs, "wall 1.81 m ahead" when planning, stopped at 1.15 of 1.45 m
        # with the nose at the tile's far edge, taken as crossed, tilt 21 roll 21 on the ribs)
        self.nose_skip = None
        r_ = self.robot(p['global_frame'])
        if BOX_TILES and r_ is not None and \
                (str(o.type).startswith('terrain') or o.type == 'course_step'):
            ex_, ey_, _ = pose_xyyaw(o.entry_pose)
            ent = math.cos(r_[2]) * (ex_ - r_[0]) + math.sin(r_[2]) * (ey_ - r_[1])
            self.nose_skip = (r_[0], r_[1], r_[2], max(0.0, ent) + max(float(o.depth), 1.02))
        try:
            self.run_terrain(o, plan, gh, start=(x, y, yaw))
        finally:
            self.nose_skip = None
        self.set_state('SETTLE', gh)
        self.hold(p['settle_time'], gh)
        self.to_flat(gh)
        self.slam_pause(False)
        self.clear_local_costmap()
        return o

    def run_plan(self, o, plan, gh):
        """Drive the crossing plan, one segment per gait, from the crossing start (squared up,
        cross_standoff in front of the entry edge). Raises Retryable (backed off and tried
        again) or Aborted (given up on); returns when the body is over the far side."""
        p = self.p
        total = sum(seg.distance for seg in plan)
        done = 0.0
        lean = math.degrees(max(abs(self.tilt[0]), abs(self.tilt[1])))
        if lean >= 18.0 and getattr(self, 'cross_type', '') not in ('stairs', 'curtain'):
            # half over a box edge at the start (steeper than any ramp face): a committed
            # crossing from there fell at 34 deg (R5 A tr137 t2, terrain_triangles 20 started
            # at tilt 25 after the frozen back-offs were spent). Not from here
            raise Aborted(f'{o.type} {o.id}: leaning {lean:.0f} deg at the crossing start '
                          '(half over an edge): not crossing from here')
        zt0 = lookup_z_tilt(self.tf_buffer, p['global_frame'], p['robot_frame'])
        self.cross_z0 = zt0[0] if zt0 is not None else None
        if HSTEP_FRONT is not None and BOX_TILES and plan and \
                getattr(self, 'cross_type', o.type) not in ('stairs', 'curtain') and \
                plan[0].gait == 'rug_general' and \
                is_step_up(getattr(o, 'entry_step_height', 0.0), o.type):
            # opt-in (caven 2026-11-25 real dog, triangles from the far side: "rugged general
            # seems to be indeed the wrong choice here ... h-step for stepping up the 2 front
            # legs, then general for the traversing"): H-Step from the start until base_link
            # is HSTEP_FRONT m past the entry edge (front feet ~0.3 m further, up on the box),
            # stop, settle, switch to rugged General, on over the top and down in it
            d1 = p['cross_standoff'] + HSTEP_FRONT
            s0 = plan[0]
            if s0.distance > d1 + 0.05:
                plan = [Segment('rug_h_step', d1, s0.speed, s0.auto),
                        Segment('rug_general', s0.distance - d1, s0.speed, s0.auto)] + plan[1:]
                self.hstep_split = True
                self.get_logger().info(f'{o.type} {o.id}: H-Step for the front legs up '
                                       f'({d1:.2f} m), then rug_general')
        split_ = getattr(self, 'hstep_split', False)
        self.hstep_split = False
        for i, seg in enumerate(plan):
            if seg.gait != self.current_gait:
                if split_ and i == 1 and self.current_gait == 'rug_h_step':
                    self.hstep_ok = False
                    seg = self.hstep_switch(seg, gh)
                    if self.hstep_ok:
                        self.junction_look_around(o, gh)
                    elif self.junction_looks.pop(o.id, None) is not None:
                        # real dog full8 391.5 s: the switch refused ("slid back 5+ cm"), the
                        # look turned 91 deg in H-Step sliding off the front edge, fell back off
                        self.get_logger().warn(f'junction look on {o.type} {o.id}: skipped, the '
                                               'H-Step -> General switch did not go through')
                else:
                    self.switch_gait(seg.gait, gh)
            timeout = seg.distance / max(seg.speed, 0.02) * p['cross_timeout_factor'] \
                + p['cross_timeout_extra'] + self.climb_extra(seg.gait, seg.speed)
            try:
                self.drive_straight(seg.distance, seg.speed, gh, f'CROSS:{i + 1}/{len(plan)}',
                                    timeout, True)
            except Retryable as e:
                went_in = done + self.last_along
                if self.below_box():
                    # a step-up stalled with the body still on the floor: never "crossed".
                    # Real dog 24 Nov (box_0811, blocks, 23 cm step): stalled 0.30 m in at the
                    # box face, "a cell in a turn, taking it as crossed" with the body +0.02 m up,
                    # and the mission reported complete
                    self.get_logger().warn(f'{e}: {went_in:.2f} m in but the body rose only '
                                           f'{self.rise():+.2f} m: not up, not crossed')
                    # (0.25, was 0.15: E tr334 t1 rerun, triangles 9 on trial 1's start-cell
                    # wall stalled 0.15 and 0.20 m in, each with a 20 s push, 6 collisions,
                    # before a 0.14 m stall at 407 s wrote it off)
                    # (0.15-0.25 m in only with the body level, under 3 deg: a climb that
                    # stalled on the face pitches up first)
                    if self.rise() < 0.02 and o.type not in ('stairs', 'curtain') and \
                            (went_in < 0.15 or
                             (went_in < 0.25 and
                              max(abs(self.tilt[0]), abs(self.tilt[1])) < math.radians(3.0))):
                        # stopped dead at the line-up, nothing climbed: a wall, not a tile face
                        # (the face is 0.3 m+ on from the line-up spot). No 3/4-speed retry
                        # into it. E tr322 t1: phantom triangles 9/8 on trial 1's start-cell
                        # walls, stalled 0.09 m in, retried, 8 collisions, ~8 min
                        self.send_vel()
                        raise Aborted(f'{o.type} {o.id}: stalled {went_in:.2f} m in with no '
                                      'rise: a wall, not a tile')
                elif i == len(plan) - 1 and went_in >= total - 0.35:
                    # stalled with the last 35 cm or less to go (a wall or the next cell's edge just
                    # past the end): the body is over it. Done, not a call for a person
                    # (challenge course 1 waited out the clock 12 cm short of the end)
                    self.get_logger().warn(f'{e}: {total - went_in:.2f} m short of the end, '
                                           'taking it as crossed')
                    done = total
                    break
                t = self.config.type_by_name(o.type)
                # 0.3 m in when the nose check stopped it (round 56 seed 501: 0.40 m in, "needs
                # a person"); 0.5 m after a plain stall
                least_in = 0.3 if 'off the nose' in str(e) else 0.5
                # (not the stairs: 546 r301 D stalled 0.52 m into a 0.95 m stairs crossing
                # with a wall at the nose, took it as crossed, and the scorer had it beside
                # them; the mission then left without the stairs)
                if not self.below_box() and \
                        i == len(plan) - 1 and went_in >= least_in and not (t is not None and
                                                                 t.push_through) \
                        and o.type != 'stairs' and not self.stairs_shaped_step(o) \
                        and self.wall_at_nose():
                    # (nor stairs-shaped under another label: E tr729 t2, triangles 19 crossed
                    # as the stairs, stalled at 0.77 of 1.15 m on the top step, tilt 28, "a
                    # cell in a turn, taking it as crossed", frozen there to the end)
                    # stalled with the nose at a wall the map didn't show when planning: a cell
                    # in a 90 deg turn (4x5 seed 302, rounds 21-28: "too far to back out, needs
                    # a person" on the first crossing every round). The dog is on the cell;
                    # the explorer turns there
                    self.get_logger().warn(f'{e}: a wall at the nose {went_in:.2f} m in: a cell '
                                           'in a turn, taking it as crossed')
                    done = total
                    break
                # capped at 1.57 m past the entry: the cloth hangs mid-cell, so a track the
                # detector merged with the terrain behind it (540 r414 E: curtain 1 1.74 m deep,
                # stalled 2.21 of 2.89 m in, 1.2 m past the cloth) is through by then. It backed
                # out 2.26 m through the curtain, timed out, and walked back the long way
                if t is not None and t.push_through and \
                        went_in >= p['cross_standoff'] + min(o.depth + 0.20, 1.57):
                    # (0.20, not 0.35: 545 r367 D stalled at 0.79 of 1.37 m, scored as crossed,
                    # and went the long way round)
                    # the body 0.2 m past the cloth's far face: it did give way, the stall is
                    # on the floor beyond (545 r356 D stalled at 0.99 of 1.37 m through its
                    # real curtain, took it as "not a curtain" and never crossed it again; the
                    # scorer had it crossed). A wall stops the nose at the face, ~0.15 m in
                    self.get_logger().warn(f'{e}: {went_in:.2f} m in, through the cloth: '
                                           'taking it as crossed')
                    done = total
                    break
                if t is not None and t.push_through and \
                        went_in >= p['cross_standoff'] + 0.05:
                    # the nose 0.2 m+ past the cloth face (a wall stops it ~0.15 m in): it gave
                    # way, the stall is something else. Back out and try again, not "not a
                    # curtain": 545/546 stalled 0.5-0.8 m into their real curtains and dropped
                    # them (r356, r360, r367 D; the scorer had two of them crossed)
                    self.back_out(went_in, gh)
                    raise Retryable(f'{e} ({went_in:.2f} m in, past the cloth face)', 0.0)
                if t is not None and t.push_through and \
                        o.id in getattr(self, 'curtain_said_yes', set()) and \
                        o.id not in self.__dict__.setdefault('curtain_stall_retry', set()):
                    # the camera said curtain: a stall at the face is the line-up (the cloth's
                    # frame, off its middle), not a wall. Back out and line up again, once.
                    # 550 r522/r525 A and 552 r522 A stalled 0.12-0.18 m in on confirmed
                    # curtains, gave them up and never crossed
                    self.curtain_stall_retry.add(o.id)
                    self.back_out(went_in, gh)
                    raise Retryable(f'{e} ({went_in:.2f} m in, a curtain by the camera: lining '
                                    'up again)', 0.0)
                if t is not None and t.push_through:
                    # it should have given way (a curtain) and didn't: a wall, a prop, or a
                    # curtain weighted down. Back out and never try this one again.
                    self.back_out(went_in, gh)
                    raise Aborted(f'{o.type} {o.id} {NOT_PASSABLE} ({e})')
                if went_in > p['backout_max_dist']:
                    raise Aborted(f'{e}; {went_in:.2f} m onto the obstacle, too far to back '
                                  'out on its own, needs a person')
                raise Retryable(str(e), went_in)
            done += seg.distance
            self.set_state('CROSS', gh, done / total)

    def vary_retry(self, o, plan, attempt, gh):
        """A retry that changes something (caven 2026-11-11), not the same attempt again: the
        highest-step gait at 3/4 speed, and a 10 cm side shift (left on the 2nd attempt, right on
        the 3rd) when the cell is wide enough for the body to stay clear of its side walls."""
        gait = 'rug_h_step'
        stairs_ = o.type == 'stairs' or self.stairs_shaped_step(o)
        if stairs_:
            # crossed as the stairs (stairs-shaped under another label): keep the stairs plan's
            # gait. K tr733 t2: course_step 23 "stairs-shaped: crossing it as the stairs", then
            # "retry 2: rug_general at 3/4 speed" (the step-up gait for a 0.11 m entry) took
            # the real stairs in rug_general, a gait FAIL on a complete run
            gait = plan[0].gait if plan else gait
        elif is_step_up(o.entry_step_height, o.type) or (BOX_TILES and o.type == 'curtain'):
            gait = step_up_gait(gait, BOX_STEP, 'terrain')   # a box tile: its own gait
        # 3/4 speed, but never under TERRAIN_MIN_SPEED off the stairs (caven 24 Nov: 0.20 m/s
        # least on every terrain; a retry at 0.15 broke that)
        lo = 0.0 if stairs_ else STEPUP_SPEED    # = TERRAIN_MIN_SPEED
        out = [Segment(gait, seg.distance, max(seg.speed * 0.75, min(seg.speed, lo)), seg.auto)
               for seg in plan]
        shift = 0.10 if attempt % 2 == 0 else -0.10
        room = o.face_width / 2 - 0.20 - 0.08          # body 40 cm wide, 8 cm to spare
        if stairs_:
            # no side shift on the stairs: the landing past them is a 1.02 m cell. G tr232 t2's
            # retry 2 went 10 cm left, drifted to yaw 186 on the way down, hit the landing's
            # side wall (1.19,4.32), stalled at 0.99 of 1.30 m with the hind feet on the step
            # (tilt 17) and froze there for the last 280 s
            room = 0.0
        msg = f'retry {attempt}: {gait} at 3/4 speed'
        if room >= abs(shift):
            msg += f', {abs(shift) * 100:.0f} cm to the {"left" if shift > 0 else "right"}'
            speed = 0.08
            end = time.monotonic() + abs(shift) / speed
            period = 1.0 / self.p['cmd_rate']
            while time.monotonic() < end:
                self.check_cancel(gh)
                self.send_vel(vy=speed if shift > 0 else -speed)
                time.sleep(period)
            self.hold(0.3, gh)
        self.get_logger().info(msg)
        return out

    def execute(self, gh):
        result = CrossObstacle.Result()
        if not self.busy.acquire(blocking=False):
            gh.abort()
            result.message = 'busy'
            return result
        try:
            req = gh.request
            # by id as the curtain: cross it as the curtain whatever /obstacles calls it now
            # (and as the stairs: a stairs flight read as a course step, 541 r286-r287)
            self.type_override = {req.obstacle_id: req.obstacle_type} \
                if req.obstacle_id and req.obstacle_type in ('curtain', 'stairs') else {}
            self.tile_asked = {req.obstacle_id: req.obstacle_type} \
                if BOX_TILES and req.obstacle_id and \
                str(req.obstacle_type).startswith('terrain') else {}
            self.side_nudge = {}         # side_room_nudge: per crossing
            o = None
            for _ in range(20):          # give /obstacles a moment after start-up
                o = self.find_track(req.obstacle_id, req.obstacle_type)
                if o is not None:
                    break
                time.sleep(0.1)
            if o is None:
                raise Aborted('no matching confirmed obstacle')
            result.obstacle_id = o.id
            plan = self.config.plan(o.type, o.depth, o.entry_step_height,
                                    self.p['cross_standoff'])
            if not plan:
                raise Aborted(f'no crossing plan for type {o.type} '
                              f'(step {o.entry_step_height:.2f} m)')
            self.get_logger().info(
                f'crossing obstacle {o.id} ({o.type}), step {o.entry_step_height:.3f} m, '
                f'depth {o.depth:.2f} m, plan '
                + ', '.join(f'{s.gait} {s.distance:.2f} m @ {s.speed:.2f}' for s in plan))

            if self.p['ensure_auto_mode']:
                self.send_code(cmds.AUTO_MODE, 'auto mode')
                self.hold(1.0, gh)
            if self.current_gait != self.walk_gait and (
                    self.current_gait is not None or self.p['walk_gait']):
                # e.g. left in a crossing gait by an earlier abort, a cell, or the operator
                self.get_logger().info(f'starting in {self.current_gait}')
                self.to_flat(gh)
            self.t_goal = time.monotonic()

            attempts = max(1, self.p['cross_attempts'])
            first_id = o.id
            for n in range(1, attempts + 1):
                try:
                    o = self.attempt(o, gh, n)
                    break
                except Retryable as e:
                    late = time.monotonic() - self.t_goal > self.p['cross_budget']
                    # a terrain cell whose line-up spot Nav2 can't reach: the next attempt from
                    # the same place fails the same way. Hand it back to the mission, which
                    # explores elsewhere first (4x6b round 79: 60-90 s on one cell on 503, 507
                    # and 508). The stairs and the curtain are must-dos and keep their tries.
                    # The stairs and curtain after their second attempt: giving them up after
                    # one (4x6c r101-r103) left curtains on 513 and 514 for minutes
                    far = False
                    if 'pre-stage pose' in str(e) and o.type in ('stairs', 'curtain'):
                        # still more than 1.2 m off its line-up spot after three Nav2 tries:
                        # no way there from this side (behind terrain cells), and a second
                        # attempt from the same place is 25-50 s more of the same. The mission
                        # walks the SLAM route over the cells in between (541 r297 I: 52 s
                        # on two attempts, then the route)
                        rb = self.robot(self.p['global_frame'])
                        sx, sy, _ = self.staging_pose(o, getattr(self, 'standoff', 0.85))
                        far = rb is not None and math.hypot(sx - rb[0], sy - rb[1]) > 1.2
                    unreachable = ('pre-stage pose' in str(e) or 'walking in blind' in str(e)) \
                        and (o.type not in ('stairs', 'curtain') or n >= 2 or far)
                    # (the blind wall check gave the same answer 3 times, 52 s, on a course
                    # step: 4x6c round 117 seed 510)
                    if n == attempts or late or unreachable:
                        if e.backout > 0.01:
                            self.back_out(e.backout, gh)
                        raise Aborted(f'gave up after {n} attempts'
                                      + (' (out of time)' if late else '') + f', last: {e}')
                    self.get_logger().warn(f'attempt {n}/{attempts} failed: {e}; recovering '
                                           'and retrying')
                    if e.backout > 0.01:
                        self.back_out(e.backout, gh)
                    else:
                        self.to_flat(gh)
                    self.slam_pause(False)   # back on flat ground
                    self.set_state(f'RETRY:{n + 1}/{attempts}', gh)
                    self.hold(self.p['settle_time'], gh)
                    # the obstacle may have been re-detected under a new id
                    o = self.track_by_id(o.id) or self.find_track(0, o.type) or o

            for oid in {first_id, o.id}:
                self.crossed_pub.publish(UInt32(data=oid))
            if self.p['look_time'] > 0:
                self.set_state('LOOK', gh, 1.0)
                self.hold(self.p['look_time'], gh)
            self.set_state('DONE', gh, 1.0)
            result.success = True
            # the type it was crossed as: a rubble cell crossed in General relabelled itself
            # stairs on the way over, and the mission took the stairs as done (4x6c round 123
            # seed 512)
            # The final type still counts when the gait could climb it: the stairs picked as
            # triangles and relabelled after (4x6c round 110 seed 510) went over in H-Step
            done_as = o.type if 'rug_h_step' in getattr(self, 'planned_gaits', {'rug_h_step'}) \
                else getattr(self, 'planned_type', o.type)
            if getattr(self, 'planned_type', '') == 'stairs' and o.type != 'stairs':
                # planned as the stairs, relabelled triangles on the way over (the top step
                # averaged under 11.5 cm): still the stairs (4x6c round 127 seed 510, no exit)
                done_as = 'stairs'
            from_ = self.__dict__.get('stairs_check_from', {}).get(o.id)
            top_ = getattr(self, 'ai_top', None)
            if done_as == 'stairs' and from_ is not None and top_ is not None and top_ < 0.25:
                # retyped by the camera checks but the AI walk rose under 0.25 m (the real stairs
                # +0.34): a tile, not the stairs done (full run 26 Nov: terrain_cell 42, +0.17)
                self.get_logger().warn(f'{from_} {o.id}: crossed in AI but rose only '
                                       f'{top_:+.2f} m: not the stairs, crossed as {from_}')
                done_as = from_
            # (marked when it went the stairs way by its shape: the mission then runs its stairs
            # credit test, rise + ended across, on it. H tr1052 t2: triangles 16 crossed as the
            # stairs +0.13 m, no credit, the stairs hunted to the end)
            sh_ = ' stairs-shaped' if done_as != 'stairs' and (
                self.stairs_shaped_step(o) or self.vlm_stairs(o)) else ''
            result.message = f'crossed obstacle {o.id}{sh_} ({done_as})'
            gh.succeed()
        except Aborted as e:
            self.send_vel()
            result.success = False
            result.message = str(e)
            if isinstance(e, Overridden):
                self.get_logger().warn(f'crossing stopped: manual override '
                                       f'(gait is {self.current_gait})')
            else:
                self.get_logger().error(f'crossing aborted: {e} '
                                        f'(gait left as {self.current_gait})')
            self.set_state('ABORTED')
            if gh.is_cancel_requested:
                gh.canceled()
            else:
                gh.abort()
        finally:
            self.send_vel()
            self.exit_ai('crossing ended')     # no-op unless STAIRS left the dog in AI
            self.slam_pause(False)
            self.set_state('MANUAL_OVERRIDE' if self.override.engaged else 'IDLE')
            self.busy.release()
        return result


def main():
    # keep the context alive on Ctrl-C / SIGTERM so the AI gait can still be left on shutdown
    init_keep_context_on_signal()
    node = CrossingManager()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        # spin_once with a timeout, not spin(): without rclpy's signal handler, a blocking wait
        # with nothing arriving would never let Python see Ctrl-C / SIGTERM
        while rclpy.ok():
            ex.spin_once(timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutting_down = True      # a running STAIRS stops at its next move
        try:
            node.send_vel()
        except Exception:
            pass   # context already shut down by Ctrl-C
        node.exit_ai('node shutting down')
        node.destroy_node()
        rclpy.try_shutdown()
