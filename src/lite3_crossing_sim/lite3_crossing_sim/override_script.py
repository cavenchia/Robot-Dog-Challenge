"""override_script: plays a scripted operator for the manual-override tests.

It drives the real OverrideController (the same code as the keyboard teleop). Parameter
`script` is a JSON list of events, run in order:
  {"wait_state": "SQUARE_UP", "source": "crossing", "occurrence": 1}
        wait until /crossing_manager/state (or "mission": /mission/state) starts with this,
        for the n-th time
  {"engage": true}                   take over
  {"drive": [vx, vy, wz], "for": 2.0} drive with the teleop
  {"sleep": 1.0}
  {"release": "retry"}               hand back ("retry" or "skip")
  {"command": "skip"}                send a mission command without taking over

While engaged it counts /cmd_vel messages that did not come from the teleop (anything that is
neither zero nor the teleop's velocity). At the end it logs OVERRIDE_SCRIPT_RESULT {json}.
"""

import json
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from lite3_obstacle_crossing.override import (MISSION_STATE_TOPIC, OverrideController,
                                              latched_qos)


class OverrideScript(Node):

    def __init__(self):
        super().__init__('override_script')
        self.declare_parameter('script', '[]')
        self.script = json.loads(self.get_parameter('script').value)
        self.ctl = OverrideController(self)
        self.seen = {'crossing': [], 'mission': []}
        self.pose = None
        self.foreign = 0
        self.teleop_vel = (0.0, 0.0, 0.0)
        self.engaged_at = None
        self.moves = []
        be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(String, '/crossing_manager/state',
                                 lambda m: self._state('crossing', m.data), 50)
        self.create_subscription(String, MISSION_STATE_TOPIC,
                                 lambda m: self._state('mission', m.data), latched_qos())
        self.create_subscription(String, '/sim/status', self._status, 10)
        self.create_subscription(Twist, '/cmd_vel', self._cmd, be)

    def _state(self, source, s):
        seen = self.seen[source]
        if not seen or seen[-1] != s:
            seen.append(s)

    def _status(self, msg):
        d = json.loads(msg.data)
        self.pose = (d['x'], d['y'], d['yaw_deg'])

    def _cmd(self, msg):
        if self.engaged_at is None or time.monotonic() - self.engaged_at < 0.3:
            return
        v = (msg.linear.x, msg.linear.y, msg.angular.z)
        if max(map(abs, v)) < 1e-6:
            return
        if max(abs(a - b) for a, b in zip(v, self.teleop_vel)) < 1e-6:
            return
        self.foreign += 1
        self.get_logger().error(f'foreign /cmd_vel while overridden: {v}')

    def occurrences(self, source, prefix):
        return sum(1 for s in self.seen[source] if s.startswith(prefix))

    def run(self):
        time.sleep(1.0)
        for ev in self.script:
            self.get_logger().info(f'event {ev}')
            if 'wait_state' in ev:
                src, pre, n = ev.get('source', 'crossing'), ev['wait_state'], ev.get('occurrence', 1)
                while rclpy.ok() and self.occurrences(src, pre) < n:
                    time.sleep(0.02)
            elif 'engage' in ev:
                self.ctl.engage()
                self.engaged_at = time.monotonic()
            elif 'drive' in ev:
                start = self.pose
                self.teleop_vel = tuple(float(v) for v in ev['drive'])
                end = time.monotonic() + ev.get('for', 1.0)
                while time.monotonic() < end:
                    self.ctl.set_velocity(*self.teleop_vel, hold=0.3)
                    time.sleep(0.1)
                self.ctl.stop()
                time.sleep(0.5)
                self.teleop_vel = (0.0, 0.0, 0.0)
                moved = math.hypot(self.pose[0] - start[0], self.pose[1] - start[1])
                turned = abs((self.pose[2] - start[2] + 180) % 360 - 180)
                self.moves.append({'moved': round(moved, 3), 'turned_deg': round(turned, 1)})
            elif 'sleep' in ev:
                time.sleep(ev['sleep'])
            elif 'release' in ev:
                self.engaged_at = None
                self.ctl.release(ev['release'])
            elif 'command' in ev:
                self.ctl.send_command(ev['command'])
        self.get_logger().info('OVERRIDE_SCRIPT_RESULT ' + json.dumps(
            {'foreign_cmd_vel': self.foreign, 'moves': self.moves}))


def main():
    rclpy.init()
    node = OverrideScript()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    threading.Thread(target=node.run, daemon=True).start()
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
