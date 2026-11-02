"""mission_runner: runs a list of steps from a YAML file.

Steps (see config/mission_example.yaml):
  - goto: [x, y, yaw_deg]                 Nav2 goal in the global frame
    or goto: {pose: [x, y, yaw_deg], retries: 2, timeout: 120, on_fail: operator}
  - cross: {type: stairs}                 cross the nearest confirmed, uncrossed obstacle of a type
      optional: search_spin: true         turn on the spot, stopping to look, until found (default)
                search_waypoints: [[x, y, yaw_deg], ...]   drive these while looking
                inspect_unknown: true   then drive up to obstacles seen too far away to classify
                explore: true           then walk round raised things seen with no entry (an
                                        obstacle seen side-on) and look from their other sides
                timeout: 60             search timeout (s)
                cross_timeout: 400      give up on one crossing goal after this (s)
                retries: 1              search + cross again this many times on failure
                on_fail: operator       see below
  - wait: 2.0                             seconds
  - gait: flat_medium                     send a gait from obstacles.yaml
  - auto_mode: true                       send lite3_auto

Top level, next to `steps:`, `on_fail:` sets the default for every step.

Failures. A failed step is retried `retries` times (goto default goto_retries, cross default
cross_retries). When the retries are used up, `on_fail` decides:
  operator (default)  stop, publish WAITING_OPERATOR on /mission/state and wait for
                      "retry", "skip" or "abort" on /mission/command (the teleop's r / n / k keys)
  skip                log it and go on to the next step
  stop                end the mission

Manual override. While /manual_override is True the mission publishes nothing on /cmd_vel,
cancels its Nav2 goal and waits. When control is handed back it retries the step it was on,
or skips it if the operator chose skip (for example after driving the dog over the obstacle).

The dog finds obstacles itself: nothing in the mission says where an obstacle is.
"""

import math
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
import tf2_ros

from nav2_msgs.action import NavigateToPose
from transfer_interfaces.msg import MotionSimpleCMD
from lite3_obstacle_msgs.action import CrossObstacle
from lite3_obstacle_msgs.msg import ObstacleArray

from . import lite3_commands as cmds
from .obstacle_types import load_config
from .override import MISSION_STATE_TOPIC, OverrideListener, latched_qos
from .ros_utils import lookup_xyyaw, make_pose_stamped, pose_xyyaw, velocity_qos

ON_FAIL = ('operator', 'skip', 'stop')
NEEDS_PERSON = 'needs a person'     # crossing_manager says this when it stopped on the obstacle


class Paused(Exception):
    """Manual override engaged in the middle of a step."""


class NeedsOperator(Exception):
    """The crossing stopped part-way onto an obstacle. Retrying on our own is not safe."""


class MissionRunner(Node):

    def __init__(self):
        super().__init__('mission_runner')
        self.declare_parameter('mission_file', '')
        self.declare_parameter('config_file', '')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('cmd_vel_best_effort', True)
        self.declare_parameter('search_spin_speed', 0.3)   # rad/s
        self.declare_parameter('start_delay', 2.0)
        # Wait for Nav2 to report active before the first step (std_srvs/Trigger of the Nav2
        # lifecycle manager). Empty disables. If the service never appears (another Nav2 setup)
        # the mission starts anyway after nav2_service_wait.
        self.declare_parameter('nav2_active_service', '/lifecycle_manager_navigation/is_active')
        self.declare_parameter('nav2_service_wait', 10.0)
        self.declare_parameter('nav2_active_timeout', 90.0)
        self.declare_parameter('inspect_standoff', 1.6)
        self.declare_parameter('search_step_deg', 40.0)
        self.declare_parameter('search_dwell', 2.0)
        self.declare_parameter('explore_clearance', 1.5)   # viewpoint distance beyond the cluster edge
        self.declare_parameter('explore_max', 4)            # clusters to walk round per search
        self.declare_parameter('goto_timeout', 120.0)
        self.declare_parameter('goto_retries', 2)
        self.declare_parameter('cross_timeout', 400.0)
        self.declare_parameter('cross_retries', 1)
        self.declare_parameter('on_fail', 'operator')
        self.declare_parameter('operator_timeout', 0.0)    # 0 = wait for the operator forever
        self.declare_parameter('release_command_wait', 1.0)
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        with open(gp('mission_file')) as f:
            mission = yaml.safe_load(f)
        self.steps = mission['steps']
        self.config = load_config(gp('config_file'))
        self.frame = gp('global_frame')
        self.robot_frame = gp('robot_frame')
        self.spin_speed = gp('search_spin_speed')
        self.start_delay = gp('start_delay')
        self.inspect_standoff = gp('inspect_standoff')
        self.search_step_deg = gp('search_step_deg')
        self.search_dwell = gp('search_dwell')
        self.explore_clearance = gp('explore_clearance')
        self.explore_max = gp('explore_max')
        self.goto_timeout = gp('goto_timeout')
        self.goto_retries = gp('goto_retries')
        self.cross_timeout = gp('cross_timeout')
        self.cross_retries = gp('cross_retries')
        self.on_fail = mission.get('on_fail', gp('on_fail'))
        self.operator_timeout = gp('operator_timeout')
        self.release_command_wait = gp('release_command_wait')
        if self.on_fail not in ON_FAIL:
            raise ValueError(f'on_fail must be one of {ON_FAIL}')
        cb = ReentrantCallbackGroup()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=cb)
        self.cross = ActionClient(self, CrossObstacle, 'cross_obstacle', callback_group=cb)
        self.cmd_pub = self.create_publisher(Twist, gp('cmd_vel_topic'),
                                             velocity_qos(gp('cmd_vel_best_effort')))
        self.simple_pub = self.create_publisher(MotionSimpleCMD, '/simple_cmd', 10)
        self.state_pub = self.create_publisher(String, MISSION_STATE_TOPIC, latched_qos())
        self.obstacles = None
        self.create_subscription(ObstacleArray, '/obstacles',
                                 lambda m: setattr(self, 'obstacles', m), 10, callback_group=cb)
        self.unexplored = None
        self.explored_ids = set()
        self.create_subscription(ObstacleArray, '/obstacles/unexplored',
                                 lambda m: setattr(self, 'unexplored', m), 10, callback_group=cb)
        self.override = OverrideListener(self, cb)
        self.done = False
        self.success = False
        self.skipped = []

    def log(self, s):
        self.get_logger().info(s)

    def set_state(self, s):
        self.state_pub.publish(String(data=s))

    # ---------------------------------------------------------------- motion helpers
    def check_pause(self):
        if self.override.engaged:
            raise Paused()

    def stop(self):
        if not self.override.engaged:
            self.cmd_pub.publish(Twist())

    def sleep(self, seconds):
        """Sleep, but wake up for a manual override."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.check_pause()
            time.sleep(0.05)

    def wait_future(self, fut, timeout=None, on_pause=None):
        start = time.monotonic()
        while not fut.done():
            if self.override.engaged:
                if on_pause:
                    on_pause()
                raise Paused()
            if timeout and time.monotonic() - start > timeout:
                return None
            time.sleep(0.05)
        return fut.result()

    def run_action(self, client, goal, name, timeout):
        """Send a goal and wait for the result. Cancels it on timeout or manual override.
        Returns the result wrapper or None."""
        if not client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(f'{name} action server not available')
            return None
        handle = self.wait_future(client.send_goal_async(goal), 10.0)
        if handle is None or not handle.accepted:
            self.get_logger().error(f'{name} goal rejected')
            return None

        def cancel():
            self.get_logger().warn(f'cancelling {name}')
            handle.cancel_goal_async()

        r = self.wait_future(handle.get_result_async(), timeout, on_pause=cancel)
        if r is None:
            self.get_logger().error(f'{name} timed out after {timeout:.0f} s')
            cancel()
            self.sleep(0.5)
        return r

    def goto(self, x, y, yaw_deg, timeout=None):
        g = NavigateToPose.Goal()
        g.pose = make_pose_stamped(self.frame, self.get_clock().now().to_msg(), x, y,
                                   math.radians(yaw_deg))
        r = self.run_action(self.nav, g, 'navigate_to_pose', timeout or self.goto_timeout)
        return r is not None and r.status == GoalStatus.STATUS_SUCCEEDED

    def have_obstacle(self, type_name):
        if self.obstacles is None:
            return False
        return any(o.confirmed and not o.crossed and o.type == type_name
                   for o in self.obstacles.obstacles)

    def spin_search(self, type_name, timeout):
        """Turn on the spot in search_step_deg steps, stopping search_dwell s at each so the
        detector gets steady views, until a confirmed obstacle of the type shows up or one
        full turn is done."""
        start = time.monotonic()
        steps = int(math.ceil(360.0 / self.search_step_deg))
        for _ in range(steps + 1):
            end = time.monotonic() + self.search_dwell
            while time.monotonic() < end:
                self.check_pause()
                if self.have_obstacle(type_name):
                    self.stop()
                    return True
                self.stop()
                time.sleep(0.05)
            if time.monotonic() - start > timeout:
                break
            self.turn(math.radians(self.search_step_deg))
        self.stop()
        return self.have_obstacle(type_name)

    def turn(self, angle):
        """Turn left by angle (rad) on the spot using TF."""
        last = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
        turned = 0.0
        t_end = time.monotonic() + abs(angle) / self.spin_speed * 2 + 3
        while turned < angle and time.monotonic() < t_end:
            self.check_pause()
            t = Twist()
            t.angular.z = self.spin_speed
            self.cmd_pub.publish(t)
            time.sleep(0.05)
            cur = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame)
            if cur and last:
                turned += math.atan2(math.sin(cur[2] - last[2]), math.cos(cur[2] - last[2]))
            last = cur or last
        self.stop()

    def inspect_unknown(self, type_name):
        """Drive up to each obstacle whose type isn't known yet (seen from too far away) and
        look at it from inspect_standoff, nearest first."""
        if self.obstacles is None:
            return False
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or (0.0, 0.0, 0.0)
        todo = sorted((o for o in self.obstacles.obstacles
                       if o.type == 'unknown' and not o.crossed),
                      key=lambda o: math.hypot(o.entry_pose.position.x - robot[0],
                                               o.entry_pose.position.y - robot[1]))
        for o in todo:
            x, y, yaw = pose_xyyaw(o.entry_pose)
            d = self.inspect_standoff
            self.log(f'inspecting unknown obstacle {o.id} from {d:.1f} m')
            self.goto(x - d * math.cos(yaw), y - d * math.sin(yaw), math.degrees(yaw))
            end = time.monotonic() + 3.0
            while time.monotonic() < end:
                self.check_pause()
                if self.have_obstacle(type_name):
                    return True
                time.sleep(0.1)
        return self.have_obstacle(type_name)

    def explore_viewpoints(self, o, robot):
        """Four places to look at an unexplored cluster from, one off each side, facing its
        centre, nearest to the robot first (but never the side we already looked from)."""
        cx, cy, yaw = pose_xyyaw(o.entry_pose)
        pts = []
        for k in range(4):
            a = yaw + k * math.pi / 2
            half = (o.depth if k % 2 == 0 else o.face_width) / 2
            d = half + self.explore_clearance
            x, y = cx + d * math.cos(a), cy + d * math.sin(a)
            pts.append((x, y, math.degrees(a + math.pi)))
        seen_from = math.atan2(robot[1] - cy, robot[0] - cx)

        def key(p):
            a = math.atan2(p[1] - cy, p[0] - cx)
            same_side = abs(math.atan2(math.sin(a - seen_from), math.cos(a - seen_from))) < math.pi / 4
            return (same_side, math.hypot(p[0] - robot[0], p[1] - robot[1]))
        return sorted(pts, key=key)

    def explore_unexplored(self, type_name):
        """Walk round raised clusters that had no usable entry (e.g. the terrain box seen
        side-on: just its tall wall) and look at them from their other sides, nearest first.
        Stops as soon as an obstacle of the wanted type is confirmed."""
        if self.unexplored is None:
            return False
        robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or (0.0, 0.0, 0.0)
        todo = sorted((o for o in self.unexplored.obstacles
                       if o.confirmed and o.id not in self.explored_ids),
                      key=lambda o: math.hypot(o.entry_pose.position.x - robot[0],
                                               o.entry_pose.position.y - robot[1]))
        for o in todo[:self.explore_max]:
            self.explored_ids.add(o.id)
            self.log(f'exploring round cluster {o.id} at ({o.entry_pose.position.x:.2f},'
                     f'{o.entry_pose.position.y:.2f}), {o.depth:.1f} x {o.face_width:.1f} m')
            for x, y, yaw_deg in self.explore_viewpoints(o, robot):
                self.check_pause()
                if not self.goto(x, y, yaw_deg, timeout=min(self.goto_timeout, 30.0)):  # often unreachable: fail fast
                    continue
                end = time.monotonic() + self.search_dwell + 1.0
                while time.monotonic() < end:
                    self.check_pause()
                    if self.have_obstacle(type_name):
                        return True
                    time.sleep(0.1)
                robot = lookup_xyyaw(self.tf_buffer, self.frame, self.robot_frame) or robot
        return self.have_obstacle(type_name)

    # ---------------------------------------------------------------- steps
    def do_goto(self, arg):
        if isinstance(arg, dict):
            return self.goto(*arg['pose'], timeout=float(arg.get('timeout', self.goto_timeout)))
        return self.goto(*arg)

    def do_cross(self, spec):
        type_name = spec.get('type', '')
        timeout = float(spec.get('timeout', 60.0))
        if type_name and not self.have_obstacle(type_name):
            self.log(f'looking for {type_name}')
            self.set_state(f'SEARCH:{type_name}')
            found = False
            for wp in spec.get('search_waypoints', []):
                self.goto(*wp)
                if self.have_obstacle(type_name):
                    found = True
                    break
            if not found and spec.get('search_spin', True):
                found = self.spin_search(type_name, timeout)
            if not found and spec.get('inspect_unknown', True):
                found = self.inspect_unknown(type_name)
            if not found and spec.get('explore', True):
                found = self.explore_unexplored(type_name)
            if not found and not self.have_obstacle(type_name):
                self.get_logger().error(f'no {type_name} found')
                return False
        self.set_state(f'CROSS:{type_name}')
        g = CrossObstacle.Goal()
        g.obstacle_type = type_name
        r = self.run_action(self.cross, g, 'cross_obstacle',
                            float(spec.get('cross_timeout', self.cross_timeout)))
        if r is None:
            return False
        self.log(f'cross result: {r.result.success} {r.result.message}')
        if not r.result.success and self.override.engaged:
            raise Paused()
        if not r.result.success and NEEDS_PERSON in r.result.message:
            raise NeedsOperator(r.result.message)
        return r.result.success

    def run_step(self, kind, arg):
        if kind == 'goto':
            return self.do_goto(arg)
        if kind == 'cross':
            return self.do_cross(arg)
        if kind == 'wait':
            self.sleep(float(arg))
            return True
        if kind == 'gait':
            cmds.wait_for_subscriber(self.simple_pub, 5.0, self.get_logger(), self)
            self.simple_pub.publish(cmds.simple_cmd(MotionSimpleCMD, self.config.gaits[arg]))
            time.sleep(1.5)
            return True
        if kind == 'auto_mode':
            cmds.wait_for_subscriber(self.simple_pub, 5.0, self.get_logger(), self)
            self.simple_pub.publish(cmds.simple_cmd(MotionSimpleCMD, cmds.AUTO_MODE))
            time.sleep(1.0)
            return True
        self.get_logger().error(f'unknown step {kind}')
        return False

    def step_options(self, kind, arg):
        opts = arg if isinstance(arg, dict) else {}
        default_retries = {'goto': self.goto_retries, 'cross': self.cross_retries}.get(kind, 0)
        return int(opts.get('retries', default_retries)), opts.get('on_fail', self.on_fail)

    # ---------------------------------------------------------------- operator
    def wait_for_release(self, label):
        """Paused by the operator. Returns the command they handed back with."""
        self.set_state(f'PAUSED:{label}')
        self.get_logger().warn(f'{label}: paused for manual override')
        while self.override.engaged and rclpy.ok():
            time.sleep(0.05)
        released = time.monotonic()
        cmd = None
        while cmd is None and time.monotonic() - released < self.release_command_wait:
            cmd = self.override.command_since(released - 2.0)
            time.sleep(0.05)
        cmd = cmd or 'retry'
        self.log(f'{label}: operator handed back control: {cmd}')
        return cmd

    def wait_for_operator(self, label):
        """A step failed and its retries are used up. Wait for retry / skip / abort."""
        self.set_state(f'WAITING_OPERATOR:{label}')
        self.get_logger().error(
            f'{label} failed. Waiting for the operator: teleop r = retry, n = skip, '
            f'k = abort (or: ros2 topic pub --once /mission/command std_msgs/String '
            f'"{{data: retry}}")')
        start = time.monotonic()
        while rclpy.ok():
            if self.override.engaged:
                return self.wait_for_release(label)
            cmd = self.override.command_since(start)
            if cmd:
                self.log(f'{label}: operator says {cmd}')
                return cmd
            if self.operator_timeout and time.monotonic() - start > self.operator_timeout:
                self.get_logger().error(f'{label}: no answer from the operator, skipping')
                return 'skip'
            self.stop()
            time.sleep(0.1)
        return 'abort'

    def run_with_recovery(self, i, kind, arg):
        """Run one step with retries, manual override and on_fail. Returns True to go on."""
        label = f'step {i + 1} ({kind})'
        retries, on_fail = self.step_options(kind, arg)
        failures = 0
        while rclpy.ok():
            try:
                if self.override.engaged:
                    raise Paused()
                self.set_state(f'STEP:{i + 1}/{len(self.steps)}:{kind}')
                if self.run_step(kind, arg):
                    return True
                failures += 1
                if failures <= retries:
                    self.get_logger().warn(f'{label} failed, retry {failures}/{retries}')
                    self.sleep(1.0)
                    continue
                if on_fail == 'skip':
                    self.get_logger().error(f'{label} failed, skipping it (on_fail: skip)')
                    self.skipped.append(i + 1)
                    return True
                if on_fail == 'stop':
                    return False
                cmd = self.wait_for_operator(label)
            except Paused:
                self.stop()
                cmd = self.wait_for_release(label)
            except NeedsOperator as e:
                # never retry or skip on our own from part-way up an obstacle
                self.get_logger().error(f'{label}: {e}')
                cmd = self.wait_for_operator(label)
            if cmd == 'skip':
                self.log(f'{label} skipped by the operator')
                self.skipped.append(i + 1)
                return True
            if cmd == 'abort':
                return False
            failures = 0          # retry: a fresh set of retries
        return False

    def wait_for_nav2(self):
        """Hold the mission until Nav2 is up. A Nav2 lifecycle manager can hang in bringup (seen
        once in Gazebo: stuck at 'Configuring collision_monitor'); then every goal is rejected and
        the mission would burn all its retries in a few seconds."""
        name = self.get_parameter('nav2_active_service').value
        if not name:
            return True
        from std_srvs.srv import Trigger
        cli = self.create_client(Trigger, name, callback_group=ReentrantCallbackGroup())
        if not cli.wait_for_service(timeout_sec=self.get_parameter('nav2_service_wait').value):
            self.get_logger().warn(f'{name} not found: not waiting for Nav2 to become active')
            return True
        deadline = time.monotonic() + self.get_parameter('nav2_active_timeout').value
        while time.monotonic() < deadline:
            fut = cli.call_async(Trigger.Request())
            t0 = time.monotonic()
            while not fut.done() and time.monotonic() - t0 < 2.0:
                time.sleep(0.05)
            if fut.done() and fut.result() is not None and fut.result().success:
                self.log('Nav2 is active')
                return True
            self.get_logger().info('waiting for Nav2 to become active', throttle_duration_sec=10.0)
            time.sleep(1.0)
        self.get_logger().error(
            f'Nav2 is still not active after {self.get_parameter("nav2_active_timeout").value:.0f} s '
            '(check the lifecycle_manager_navigation log; restart lite3_navigation)')
        return False

    def run(self):
        time.sleep(self.start_delay)
        if not self.wait_for_nav2():
            self.set_state('FAILED')
            self.done = True
            return
        for i, step in enumerate(self.steps):
            (kind, arg), = step.items()
            if kind == 'cross' and isinstance(arg, str):
                arg = {'type': arg}
            self.log(f'step {i + 1}/{len(self.steps)}: {kind} {arg}')
            if not self.run_with_recovery(i, kind, arg):
                self.get_logger().error(f'step {i + 1} failed, stopping mission')
                self.set_state('FAILED')
                self.done = True
                return
        self.log('MISSION COMPLETE' + (f' (skipped steps {self.skipped})' if self.skipped else ''))
        self.set_state('COMPLETE')
        self.success = True
        self.done = True


def main():
    rclpy.init()
    node = MissionRunner()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    import threading
    worker = threading.Thread(target=node.run, daemon=True)
    worker.start()
    try:
        while rclpy.ok() and not node.done:
            ex.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        ok = node.success
        node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(0 if ok else 1)
