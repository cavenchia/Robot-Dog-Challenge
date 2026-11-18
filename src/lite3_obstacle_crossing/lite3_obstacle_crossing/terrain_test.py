"""terrain_test: staged real-robot (or bag-replay) check of the uneven-terrain crossing.

  ros2 run lite3_obstacle_crossing terrain_test --ros-args -p stage:=preflight
  ros2 run lite3_obstacle_crossing terrain_test --ros-args -p stage:=detect
  ros2 run lite3_obstacle_crossing terrain_test --ros-args -p stage:=detect -p expect:=terrain_blocks
  ros2 run lite3_obstacle_crossing terrain_test --ros-args -p stage:=gait
  ros2 run lite3_obstacle_crossing terrain_test --ros-args -p stage:=cross -p confirm_cross:=true
  ros2 run lite3_obstacle_crossing terrain_test --ros-args -p stage:=all -p confirm_cross:=true

Stages (each prints PASS / FAIL; `all` stops at the first FAIL):
  preflight  topics, TF frames, action servers, the robot driver, no manual override. Moves nothing.
  detect     IDENTIFIES THE OBSTACLE TYPE FIRST. Waits for a confirmed, uncrossed track on
             /obstacles and says what it is (the detector's type from obstacles.yaml, which
             lab cell that most likely is, which other cells read the same way) and the gait
             and speed it would cross in. Moves nothing.
  gait       runs gait_check for the gait of the detected type (or `gait`). Walks `gait_distance`
             m in open space.
  cross      sends ONE CrossObstacle goal for the detected obstacle id. Refuses to start unless
             confirm_cross:=true. Ctrl-C cancels the goal and stops the dog.

`expect` (default auto): auto accepts the lab's three real cells; or name one of terrain_blocks,
terrain_triangles, terrain_troughs (any name in names.DETECTED_AS works) to accept only the
detector types that are a right answer for it.

Names (docs/NAMING.md, lite3_obstacle_crossing/names.py): a THING name says what is physically
there (terrain_blocks, terrain_triangles, terrain_troughs); a DETECTOR type (obstacles.yaml) says how
to cross it. They differ on purpose: troughs are detected as terrain_cell, and the real triangles cell
sometimes reads as terrain_blocks (it is then crossed in H-Step). names.DETECTED_AS is the list of
right answers for each thing; this node uses it instead of its own table.

Keep a hand on the Lite3 remote (the real emergency stop) and a spotter next to the dog.
For `detect` and `cross` run obstacle_detector (and, for `cross`, crossing_manager and Nav2) first,
e.g. obstacle_crossing.launch.py. Never run `gait` or `cross` on a bag replay.
"""

import math
import os
import subprocess
import time

import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool

from lite3_obstacle_msgs.action import CrossObstacle
from lite3_obstacle_msgs.msg import ObstacleArray
from nav2_msgs.action import NavigateToPose
from transfer_interfaces.msg import MotionSimpleCMD

from . import lite3_commands as cmds
from .names import DETECTED_AS
from .obstacle_types import load_config
from .override import OVERRIDE_TOPIC, latched_qos
from .ros_utils import lookup_xyyaw, simple_cmd_qos

STAGES = ('preflight', 'detect', 'gait', 'cross', 'all')
# The lab's real cells (2026-11-03 sample layout) and the gait the team deck gives each.
REAL_CELLS = ('terrain_blocks', 'terrain_triangles', 'terrain_troughs')
CELL_GAIT = {'terrain_blocks': 'rug_h_step', 'terrain_triangles': 'rug_general',
             'terrain_troughs': 'rug_general'}
# m: the detector's min_entry_width. robot_params.yaml sets 0.45 (the code default is 0.50); the dog
# is 0.37 m wide. Override with -p min_entry_width:=...
MIN_ENTRY_WIDTH = 0.45


def wanted_types(expect):
    """Detector types that are a right answer for `expect` ('auto' = any real lab cell), or
    None if `expect` is not a name the repo knows."""
    if expect == 'auto':
        cells = REAL_CELLS
    elif expect in DETECTED_AS:
        cells = (expect,)
    else:
        return None
    types = []
    for cell in cells:
        for t in DETECTED_AS[cell]:
            if t not in types:
                types.append(t)
    return types


def likely_cell(detector_type):
    """The lab cell this detector type most likely is (its best answer), else None."""
    for cell in REAL_CELLS:
        if DETECTED_AS[cell][0] == detector_type:
            return cell
    return None


def could_be(detector_type):
    """Every lab cell for which this detector type is an accepted answer."""
    return [c for c in REAL_CELLS if detector_type in DETECTED_AS[c]]


class TerrainTest(Node):

    def __init__(self):
        super().__init__('terrain_test')
        P = self.declare_parameter
        P('stage', 'preflight')
        P('expect', 'auto')                     # auto, or a thing name such as terrain_blocks
        P('gait', '')                           # '' = the gait of the detected type
        P('gait_distance', 0.3)
        P('gait_speed', 0.1)
        P('detect_timeout', 30.0)
        P('min_entry_width', MIN_ENTRY_WIDTH)
        # gait_check drives on this topic: the lab twist_mux's navigation input (priority 10,
        # the joystick's 100 always wins). /cmd_vel is twist_mux's OUTPUT: never publish there.
        P('cmd_vel_topic', '/nav_cmd_vel')
        P('cross_timeout', 400.0)
        P('confirm_cross', False)               # must be true to move onto the terrain
        P('config_file', '')                    # obstacles.yaml ('' = the installed one)
        P('global_frame', 'map')
        P('odom_frame', 'odom')
        P('robot_frame', 'base_link')
        P('depth_topic', '/camera/depth/points')
        P('lidar_topic', '/livox/points')
        P('nav2_action', 'navigate_to_pose')
        self.gp = lambda n: self.get_parameter(n).value
        cfg = self.gp('config_file') or os.path.join(
            get_package_share_directory('lite3_obstacle_crossing'), 'config', 'obstacles.yaml')
        self.config = load_config(cfg)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.obstacles = None
        self.override_engaged = False
        self.detected = None                    # set by detect(): the obstacle we will cross
        self.create_subscription(ObstacleArray, '/obstacles',
                                 lambda m: setattr(self, 'obstacles', m), 10)
        self.create_subscription(Bool, OVERRIDE_TOPIC,
                                 lambda m: setattr(self, 'override_engaged', bool(m.data)),
                                 latched_qos())
        self.cross = ActionClient(self, CrossObstacle, 'cross_obstacle')
        self.nav = ActionClient(self, NavigateToPose, self.gp('nav2_action'))

    # ---------------------------------------------------------------- helpers
    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

    def report(self, ok, text):
        self.get_logger().info(f'[{"PASS" if ok else "FAIL"}] {text}')
        return ok

    def crossing_of(self, detector_type):
        """(gait, speed) the first segment of this detector type crosses in, or (None, None)."""
        t = self.config.type_by_name(detector_type)
        if t is None or not t.segments:
            return None, None
        return t.segments[0].gait, t.segments[0].speed

    def describe(self, o):
        p = o.entry_pose.position
        return (f'{o.type}{"" if o.confirmed else " (not confirmed)"} id {o.id} at '
                f'({p.x:.2f}, {p.y:.2f}): entry step {o.entry_step_height:.3f} m, entry '
                f'{o.entry_width:.2f} m wide, face {o.face_width:.2f} m, depth {o.depth:.2f} m, '
                f'max height {o.max_height:.2f} m, seen {o.observations}x')

    def nearest(self, tracks):
        robot = lookup_xyyaw(self.tf_buffer, self.gp('global_frame'), self.gp('robot_frame'))
        if robot is None:
            return tracks[0]
        return min(tracks, key=lambda o: math.hypot(o.entry_pose.position.x - robot[0],
                                                    o.entry_pose.position.y - robot[1]))

    # ---------------------------------------------------------------- stage: preflight
    def preflight(self):
        self.spin_for(2.0)                    # let discovery and TF fill in
        ok = True
        names = {n for n, _ in self.get_topic_names_and_types()}
        for topic in (self.gp('depth_topic'), self.gp('lidar_topic'), '/obstacles',
                      '/cmd_vel', '/imu/data'):
            found = topic in names
            ok &= self.report(found, f'topic {topic}' + ('' if found else ' (not found)'))
        for parent, child in ((self.gp('global_frame'), self.gp('robot_frame')),
                              (self.gp('odom_frame'), self.gp('robot_frame'))):
            seen = lookup_xyyaw(self.tf_buffer, parent, child, timeout=1.0) is not None
            ok &= self.report(seen, f'TF {parent} -> {child}')
        ok &= self.report(self.cross.wait_for_server(timeout_sec=3.0),
                          'action /cross_obstacle (is crossing_manager running?)')
        ok &= self.report(self.nav.wait_for_server(timeout_sec=3.0),
                          f'action /{self.gp("nav2_action")} (is Nav2 running?)')
        # /simple_cmd may only exist once someone publishes on it (the domain bridge), so a missing
        # topic name proves nothing. Create a publisher, send NOTHING, and see if a subscriber shows.
        probe = self.create_publisher(MotionSimpleCMD, '/simple_cmd', simple_cmd_qos())
        ok &= self.report(cmds.wait_for_subscriber(probe, 8.0, self.get_logger(), node=self),
                          'something subscribes to /simple_cmd (the robot driver, via the '
                          'domain bridge); a probe publisher was created, no message sent')
        self.destroy_publisher(probe)
        self.spin_for(0.5)
        ok &= self.report(not self.override_engaged, 'manual override is NOT engaged')
        return ok

    # ---------------------------------------------------------------- stage: detect (type first)
    def detect(self):
        expect = self.gp('expect')
        wanted = wanted_types(expect)
        if wanted is None:
            return self.report(False, f'expect "{expect}" is not auto or a name in '
                               'names.DETECTED_AS (e.g. terrain_blocks, terrain_triangles, '
                               'terrain_troughs)')
        self.get_logger().info(
            f'point the dog at the obstacle from 1-2 m. Identifying its type (expect: {expect}, '
            f'accepting detector types {wanted}) for up to {self.gp("detect_timeout"):.0f} s')
        end = time.monotonic() + self.gp('detect_timeout')
        latest = {}
        found = None
        while time.monotonic() < end and rclpy.ok() and found is None:
            self.spin_for(0.5)
            if self.obstacles is None:
                continue
            latest = {o.id: o for o in self.obstacles.obstacles if not o.crossed}
            hits = [o for o in latest.values() if o.confirmed and o.type in wanted]
            if hits:
                found = self.nearest(hits)
        if found is None:
            self.report(False, f'no confirmed track of type {wanted} within the timeout')
            for o in latest.values():
                self.get_logger().info(f'  saw: {self.describe(o)}')
            if not latest:
                self.get_logger().info('  no tracks at all: check the depth cloud and that '
                                       'obstacle_detector is running (preflight)')
            else:
                self.get_logger().info('  compare these numbers with obstacles.yaml; a track '
                                       'that is not confirmed needs more sightings or a closer view')
            return False
        gait, speed = self.crossing_of(found.type)
        likely = likely_cell(found.type)
        others = [c for c in could_be(found.type) if c != likely]
        self.get_logger().info(f'identified: {self.describe(found)}')
        ok = self.report(True, f'detector type {found.type}: most likely {likely or "?"}'
                         + (f', but also what {others} can read as' if others else ''))
        ok &= self.report(gait is not None,
                          f'crosses in {gait} at {speed} m/s (obstacles.yaml)')
        if likely and gait and CELL_GAIT[likely] != gait:
            self.get_logger().warn(f'note: the deck gives {likely} the gait {CELL_GAIT[likely]}, '
                                   f'this type is crossed in {gait}')
        min_w = self.gp('min_entry_width')
        ok &= self.report(found.entry_width >= min_w,
                          f'entry width {found.entry_width:.2f} m >= {min_w} '
                          "(the detector's min_entry_width; dog is 0.37 m wide)")
        if found.type == 'terrain_triangles':
            t = self.config.type_by_name('terrain_triangles')
            lo, hi = t.entry_step_height
            ok &= self.report(lo <= found.entry_step_height <= hi,
                              f'entry step {found.entry_step_height:.3f} m inside [{lo}, {hi}]: '
                              'the low ramp side, not the 20 cm ledge')
        if found.type == 'terrain_cell':
            self.get_logger().info('note: terrain_cell is the general low cell: troughs, and the '
                                   'booklet cells (slats, pipe, diagonal) not yet seen in the lab. '
                                   'All are crossed in General.')
        self.detected = dict(id=int(found.id), type=found.type, likely=likely, gait=gait)
        return ok

    # ---------------------------------------------------------------- stage: gait
    def gait(self):
        gait = self.gp('gait') or (self.detected or {}).get('gait') or 'rug_general'
        if gait not in self.config.gaits:
            return self.report(False, f'unknown gait {gait}; known: {list(self.config.gaits)}')
        self.get_logger().warn(f'gait test: {gait}, walks {self.gp("gait_distance")} m. Open '
                               'space, hand on the remote.')
        cmd = ['ros2', 'run', 'lite3_obstacle_crossing', 'gait_check', '--ros-args',
               '-p', f'gait:={gait}', '-p', f'distance:={self.gp("gait_distance")}',
               '-p', f'speed:={self.gp("gait_speed")}',
               '-p', f'cmd_vel_topic:={self.gp("cmd_vel_topic")}']
        try:
            run = subprocess.run(cmd, timeout=90)
        except subprocess.TimeoutExpired:
            return self.report(False, 'gait_check timed out')
        return self.report(run.returncode == 0, f'gait_check {gait} exit code {run.returncode}')

    # ---------------------------------------------------------------- stage: cross
    def do_cross(self):
        if not self.gp('confirm_cross'):
            return self.report(False, 'refusing to cross: set -p confirm_cross:=true once the '
                               'spotter and the remote are ready')
        if self.override_engaged:
            return self.report(False, 'manual override is engaged')
        if self.detected is None:
            # run on its own: identify the type now, the same way the detect stage does
            if not self.detect():
                return self.report(False, 'could not identify the obstacle, not crossing')
        if not self.cross.wait_for_server(timeout_sec=5.0):
            return self.report(False, '/cross_obstacle not available')
        goal = CrossObstacle.Goal()
        goal.obstacle_id = self.detected['id']
        goal.obstacle_type = self.detected['type']
        last = {'state': ''}

        def feedback(msg):
            fb = msg.feedback
            if fb.state != last['state']:
                last['state'] = fb.state
                self.get_logger().info(f'crossing: {fb.state} ({fb.progress * 100:.0f}%)')

        self.get_logger().warn(f'crossing obstacle {goal.obstacle_id} ({goal.obstacle_type}, '
                               f'likely {self.detected["likely"]}) in {self.detected["gait"]}. '
                               'Ctrl-C cancels and stops the dog.')
        fut = self.cross.send_goal_async(goal, feedback_callback=feedback)
        handle = None
        try:
            while rclpy.ok() and not fut.done():
                rclpy.spin_once(self, timeout_sec=0.05)
            handle = fut.result()
            if not handle.accepted:
                return self.report(False, 'goal rejected (busy, or override engaged)')
            res = handle.get_result_async()
            end = time.monotonic() + self.gp('cross_timeout')
            while rclpy.ok() and not res.done():
                if self.override_engaged:
                    self.get_logger().warn('manual override engaged: crossing manager has stopped')
                if time.monotonic() > end:
                    handle.cancel_goal_async()
                    self.spin_for(1.0)
                    return self.report(False, 'timed out, goal cancelled')
                rclpy.spin_once(self, timeout_sec=0.05)
            result = res.result()
            ok = result.status == GoalStatus.STATUS_SUCCEEDED and result.result.success
            return self.report(ok, f'cross result: {result.result.message}')
        except KeyboardInterrupt:
            if handle is not None:
                handle.cancel_goal_async()
                self.spin_for(1.0)
            self.get_logger().warn('cancelled by Ctrl-C')
            return False

    # ---------------------------------------------------------------- run
    def run(self):
        stage = self.gp('stage')
        if stage not in STAGES:
            self.get_logger().error(f'stage must be one of {STAGES}')
            return False
        steps = {'preflight': [self.preflight], 'detect': [self.detect], 'gait': [self.gait],
                 'cross': [self.do_cross],
                 'all': [self.preflight, self.detect, self.gait, self.do_cross]}[stage]
        for step in steps:
            if not step():
                self.get_logger().error(f'stopped at stage "{step.__name__}"')
                return False
        self.get_logger().info('all requested stages passed')
        return True


def main():
    rclpy.init()
    node = TerrainTest()
    ok = False
    try:
        ok = node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
