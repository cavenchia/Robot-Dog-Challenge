"""Manual override: the topics and the controller that the teleop (and the tests) use.

Topics
  /manual_override   std_msgs/Bool, latched (transient local). True = a person has control.
                     crossing_manager and mission_runner stop publishing /cmd_vel at once,
                     cancel their Nav2 goals and pause. It stays True until handed back, even
                     if the teleop is closed, so the dog never drives off on its own.
  /mission/command   std_msgs/String: "retry", "skip" or "abort". Sent when handing back
                     control, or to answer a mission that is waiting for the operator.
                     "start" lets a mission with `wait_for_start: true` begin.
  /mission/state     std_msgs/String, latched, from mission_runner: what it is doing.

The Lite3's own remote is still the real emergency stop. This is for nudging the dog and
carrying on with the run.
"""

import threading
import time

from geometry_msgs.msg import Twist
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from transfer_interfaces.msg import MotionSimpleCMD

from . import lite3_commands as cmds
from .ros_utils import velocity_qos, simple_cmd_qos

OVERRIDE_TOPIC = '/manual_override'
COMMAND_TOPIC = '/mission/command'
MISSION_STATE_TOPIC = '/mission/state'
COMMANDS = ('retry', 'skip', 'abort', 'start', 'stairs_done', 'curtain_done', 'finish')
# facts the operator tells the mission (after teleoping an obstacle), not hand-back commands
MARKS = ('stairs_done', 'curtain_done')


def latched_qos():
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


class OverrideListener:
    """Tracks /manual_override and /mission/command for a node that runs autonomously."""

    def __init__(self, node, callback_group=None, on_change=None, on_mark=None):
        self.engaged = False
        self._on_mark = on_mark         # called at once with stairs_done / curtain_done / finish
        self.engaged_count = 0          # goes up every time someone takes over
        self.commands = []              # (monotonic time, command)
        self._on_change = on_change
        self._log = node.get_logger()
        node.create_subscription(Bool, OVERRIDE_TOPIC, self._on_override, latched_qos(),
                                 callback_group=callback_group)
        node.create_subscription(String, COMMAND_TOPIC, self._on_command, 10,
                                 callback_group=callback_group)

    def _on_override(self, msg):
        if msg.data and not self.engaged:
            self.engaged_count += 1
            self._log.warn('MANUAL OVERRIDE: operator has control, stopping')
        elif not msg.data and self.engaged:
            self._log.info('manual override released')
        self.engaged = bool(msg.data)
        if self._on_change:
            self._on_change(self.engaged)

    def _on_command(self, msg):
        c = msg.data.strip().lower()
        if c not in COMMANDS:
            self._log.warn(f'unknown mission command "{msg.data}"')
            return
        self.commands.append((time.monotonic(), c))
        if self._on_mark is not None and (c in MARKS or c == 'finish'):
            self._on_mark(c)

    def command_since(self, t):
        """The latest hand-back command (retry / skip / abort / start / finish) received after
        monotonic time t, or None. Marks (stairs_done, curtain_done) are not hand-backs."""
        for when, c in reversed(self.commands):
            if when >= t and c not in MARKS:
                return c
        return None


class OverrideController:
    """Publishes what the operator does. Used by the keyboard teleop and by the tests.

    While engaged it sends /cmd_vel at `rate` Hz: the last velocity for `hold` seconds after it
    was set, then zero. So the dog stops on its own if the operator lets go of the key.
    """

    def __init__(self, node, cmd_vel_topic='/cmd_vel', best_effort=False, gaits=None,
                 rate=20.0, hold=0.6):
        self.node = node
        self.gaits = gaits or cmds.GAITS
        self.hold = hold
        self.engaged = False
        self.remote_mode = False        # handed to the Lite3 remote (lite3_manual)
        self.in_ai = False              # Enter AI sent by the operator (stairs only, TA rule)
        self._vel = (0.0, 0.0, 0.0)
        self._vel_until = 0.0
        self._lock = threading.Lock()
        self.override_pub = node.create_publisher(Bool, OVERRIDE_TOPIC, latched_qos())
        self.command_pub = node.create_publisher(String, COMMAND_TOPIC, 10)
        self.cmd_pub = node.create_publisher(Twist, cmd_vel_topic, velocity_qos(best_effort))
        self.simple_pub = node.create_publisher(MotionSimpleCMD, '/simple_cmd', simple_cmd_qos())
        # pick up the state if another teleop (or an earlier run of this one) left it engaged
        node.create_subscription(Bool, OVERRIDE_TOPIC, self._sync, latched_qos())
        node.create_timer(1.0 / rate, self._tick)

    def _sync(self, msg):
        self.engaged = bool(msg.data)

    def _tick(self):
        if not self.engaged or self.remote_mode:
            return
        with self._lock:
            v = self._vel if time.monotonic() < self._vel_until else (0.0, 0.0, 0.0)
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = map(float, v)
        self.cmd_pub.publish(t)

    # ---------------------------------------------------------------- actions
    def engage(self):
        if not self.engaged:
            self.node.get_logger().warn('TAKING OVER: autonomy paused')
        self.engaged = True
        self.stop()
        self.override_pub.publish(Bool(data=True))
        self.cmd_pub.publish(Twist())

    def set_velocity(self, vx=0.0, vy=0.0, wz=0.0, hold=None):
        if not self.engaged:
            self.engage()
        with self._lock:
            self._vel = (vx, vy, wz)
            self._vel_until = time.monotonic() + (self.hold if hold is None else hold)

    def stop(self):
        with self._lock:
            self._vel = (0.0, 0.0, 0.0)
            self._vel_until = 0.0

    def send_gait(self, name, settle=1.0):
        """Stop, wait `settle` s, then switch gait (never switch while walking)."""
        if not self.engaged:
            self.engage()
        self.stop()
        time.sleep(settle)
        cmds.wait_for_subscriber(self.simple_pub, 2.0, self.node.get_logger(), self.node)
        self.simple_pub.publish(cmds.simple_cmd(MotionSimpleCMD, self.gaits[name]))
        self.node.get_logger().info(f'gait -> {name}')

    def set_ai(self, on, settle=1.0):
        """Operator AI gait for the stairs (TA rule: stairs only, in at most 1 cell before, out
        at most 1 cell after; switched by command). Stops first, then Enter / Exit AI. Exit
        also puts the dog back in auto mode (obey /cmd_vel)."""
        if not self.engaged:
            self.engage()
        self.stop()
        time.sleep(settle)
        cmds.wait_for_subscriber(self.simple_pub, 2.0, self.node.get_logger(), self.node)
        self.simple_pub.publish(cmds.simple_cmd(MotionSimpleCMD,
                                                cmds.AI_ENTER if on else cmds.AI_EXIT))
        self.in_ai = bool(on)
        if not on:
            time.sleep(2.0)
            self.simple_pub.publish(cmds.simple_cmd(MotionSimpleCMD, cmds.AUTO_MODE))
        self.node.get_logger().warn('AI gait ' + ('ON (stairs only)' if on else 'OFF'))

    def to_remote(self):
        """Hand driving to the Lite3's physical remote (lite3_manual)."""
        if not self.engaged:
            self.engage()
        self.stop()
        cmds.wait_for_subscriber(self.simple_pub, 2.0, self.node.get_logger(), self.node)
        self.simple_pub.publish(cmds.simple_cmd(MotionSimpleCMD, cmds.MANUAL_MODE))
        self.remote_mode = True
        self.node.get_logger().warn('remote mode: drive with the Lite3 remote')

    def send_command(self, command):
        assert command in COMMANDS, command
        self.command_pub.publish(String(data=command))

    def release(self, command='retry'):
        """Hand control back to the mission, which then retries or skips the step it was on."""
        self.stop()
        self.cmd_pub.publish(Twist())
        if self.in_ai:
            self.set_ai(False)          # never hand back in AI
        if self.remote_mode:
            cmds.wait_for_subscriber(self.simple_pub, 2.0, self.node.get_logger(), self.node)
            self.simple_pub.publish(cmds.simple_cmd(MotionSimpleCMD, cmds.AUTO_MODE))
            self.remote_mode = False
            time.sleep(1.0)
        # command first, so the mission has it when it sees the release
        self.send_command(command)
        time.sleep(0.2)
        self.engaged = False
        self.override_pub.publish(Bool(data=False))
        self.node.get_logger().info(f'handed back to the mission: {command}')
