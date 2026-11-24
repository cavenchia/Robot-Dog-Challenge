"""teleop_override: keyboard manual override for a running mission.

  ros2 run lite3_obstacle_crossing teleop_override
  (run it in its own terminal on the laptop or group computer, same ROS_DOMAIN_ID)

Any drive key takes control at once: the mission and crossing manager stop sending /cmd_vel,
cancel Nav2 and pause. Hand back with r (retry the step it was on) or n (skip that step).
The Lite3's own remote is still the real emergency stop.
"""

import os
import select
import sys
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, String

from . import lite3_commands as cmds
from .obstacle_types import load_config
from .override import MISSION_STATE_TOPIC, OVERRIDE_TOPIC, OverrideController, latched_qos

DRONE_COMMAND_TOPIC = '/drone/command'      # drone_launch.py
DRONE_STATE_TOPIC = '/drone/state'

HELP = """
  LITE3 MANUAL OVERRIDE
  g        GO: start a mission that waits for it (wait_for_start: true)
  space    TAKE OVER and stop (the mission pauses)
  w / s    forward / back          a / d   strafe left / right
  q / e    turn left / right       x       stop
  + / -    faster / slower
  1 2 3    gait flat_slow / rug_general / rug_h_step (stops first)
  i / o    AI gait ON / OFF (stairs only: on at most 1 cell before, off at most 1 cell after;
           hand-back turns it off)
  m        hand driving to the Lite3 remote (lite3_manual)
  r        HAND BACK, retry the step the mission was on
  n        HAND BACK, skip that step (e.g. you drove it over the obstacle)
  t        tell the mission the STAIRS are done (you teleoped them); then r to hand back
  u        tell the mission the CURTAIN is done (you teleoped it); then r to hand back
  k        abort the mission (the dog stays stopped)
  l        LAUNCH NOW: the dog is in the final cell. Ends the mission, then drone_launch
           turns to the target and aims (needs drone_launch running, drone:=true)
  f        FIRE the drone by hand, any time (the dog also launches by itself once aimed)
  c        cancel the drone launch (the dog stops where it is)
  h        this help             Ctrl-C  quit (control stays with you, the dog stays stopped)
"""

GAIT_KEYS = {'1': 'flat_slow', '2': 'rug_general', '3': 'rug_h_step'}


def key_to_velocity(key, lin, ang):
    """Map a drive key to (vx, vy, wz), or None if it is not a drive key."""
    return {
        'w': (lin, 0.0, 0.0), 's': (-lin, 0.0, 0.0),
        'a': (0.0, lin * 0.7, 0.0), 'd': (0.0, -lin * 0.7, 0.0),
        'q': (0.0, 0.0, ang), 'e': (0.0, 0.0, -ang),
    }.get(key)


class TeleopOverride(Node):

    def __init__(self):
        super().__init__('teleop_override')
        # robot.launch.py's cmd_vel_out: the lab twist_mux's navigation input on unit 07
        self.declare_parameter('cmd_vel_topic', '/nav_cmd_vel')
        self.declare_parameter('cmd_vel_best_effort', False)
        self.declare_parameter('config_file', '')
        self.declare_parameter('linear_speed', 0.15)
        self.declare_parameter('angular_speed', 0.4)
        self.declare_parameter('key_hold', 0.6)    # s a key press keeps the dog moving
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        gaits = load_config(gp('config_file')).gaits if gp('config_file') else cmds.GAITS
        self.lin, self.ang = gp('linear_speed'), gp('angular_speed')
        self.ctl = OverrideController(self, gp('cmd_vel_topic'), gp('cmd_vel_best_effort'),
                                      gaits, hold=gp('key_hold'))
        self.mission_state = '?'
        self.crossing_state = '?'
        self.drone_state = '-'
        self.drone_pub = self.create_publisher(String, DRONE_COMMAND_TOPIC, 10)
        self.create_subscription(String, DRONE_STATE_TOPIC,
                                 lambda m: self._set('drone_state', m.data), latched_qos())
        self.create_subscription(String, MISSION_STATE_TOPIC,
                                 lambda m: self._set('mission_state', m.data), latched_qos())
        self.create_subscription(String, '/crossing_manager/state',
                                 lambda m: self._set('crossing_state', m.data), 10)
        self.create_subscription(Bool, OVERRIDE_TOPIC, lambda m: self.status(), latched_qos())

    def _set(self, attr, value):
        if getattr(self, attr) != value:
            setattr(self, attr, value)
            if attr == 'mission_state' and str(value).startswith('HANDOVER'):
                # the mission is frozen and asks for a person (caven 2026-11-24): ring the bell
                # three times and print it on its own line
                sys.stdout.write('\a\a\a')
                self.say(f'*** {value} ***')
                return
            self.status()

    def status(self):
        who = 'YOU (remote)' if self.ctl.remote_mode else ('YOU' if self.ctl.engaged
                                                             else 'mission')
        sys.stdout.write(f'\r\x1b[K[control: {who}] mission: {self.mission_state} | '
                         f'crossing: {self.crossing_state} | drone: {self.drone_state} | speed {self.lin:.2f} m/s ')
        sys.stdout.flush()

    def say(self, text):
        sys.stdout.write(f'\r\x1b[K{text}\r\n')
        self.status()

    def launch_now(self):
        launch_now(self.ctl, self.drone_pub)

    def on_key(self, key):
        v = key_to_velocity(key, self.lin, self.ang)
        if v is not None:
            if self.ctl.remote_mode:
                self.say('in remote mode: drive with the Lite3 remote, or r / n to hand back')
                return
            self.ctl.set_velocity(*v)
        elif key == ' ':
            self.ctl.engage()
            self.say('you have control, dog stopped')
        elif key == 'x':
            self.ctl.stop()
        elif key in '+=':
            self.lin = min(0.5, self.lin + 0.05)
        elif key in '-_':
            self.lin = max(0.05, self.lin - 0.05)
        elif key in GAIT_KEYS:
            name = GAIT_KEYS[key]
            if name not in self.ctl.gaits:
                self.say(f'no gait {name} in the config')
                return
            self.say(f'stopping, then gait {name}')
            threading.Thread(target=self.ctl.send_gait, args=(name,), daemon=True).start()
        elif key == 'm':
            self.ctl.to_remote()
            self.say('remote mode: drive with the Lite3 remote. r / n hands back to the mission')
        elif key in 'rn':
            cmd = 'retry' if key == 'r' else 'skip'
            if self.ctl.engaged:
                self.say(f'handing back to the mission ({cmd})')
                threading.Thread(target=self.ctl.release, args=(cmd,), daemon=True).start()
            else:
                self.ctl.send_command(cmd)
                self.say(f'sent "{cmd}" to the mission')
        elif key in 'io':
            on = key == 'i'
            self.say('stopping, then AI gait ' + ('ON (stairs only, drive slowly)' if on
                                                  else 'OFF'))
            threading.Thread(target=self.ctl.set_ai, args=(on,), daemon=True).start()
        elif key in 'tu':
            cmd = 'stairs_done' if key == 't' else 'curtain_done'
            self.ctl.send_command(cmd)
            self.say(f'told the mission: {cmd.replace("_", " ")} (r hands back, it carries on '
                     'from there)')
        elif key == 'g':
            if self.ctl.engaged:
                self.say('you have control: hand back with r first')
                return
            self.ctl.send_command('start')
            self.say('sent "start" to the mission')
        elif key == 'k':
            self.ctl.engage()
            self.ctl.send_command('abort')
            self.say('mission aborted, you have control')
        elif key == 'l':
            self.say('LAUNCH NOW: ending the mission, then the dog aims at the drone target')
            threading.Thread(target=self.launch_now, daemon=True).start()
        elif key == 'f':
            self.drone_pub.publish(String(data='fire'))
            self.say('sent "fire" to drone_launch')
        elif key == 'c':
            self.drone_pub.publish(String(data='cancel'))
            self.say('sent "cancel" to drone_launch')
        elif key == 'h':
            sys.stdout.write(HELP.replace('\n', '\r\n'))
        self.status()


def launch_now(ctl, drone_pub):
    """Stop the mission for good and hand the dog to drone_launch: take over (the mission
    pauses), hand back with "abort" (it ends instead of walking on), then "launch"."""
    ctl.engage()
    time.sleep(0.3)
    ctl.release('abort')
    time.sleep(0.3)
    drone_pub.publish(String(data='launch'))


def read_keys(node, stop):
    import termios
    import tty
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        while not stop.is_set() and rclpy.ok():
            r, _, _ = select.select([sys.stdin], [], [], 0.1)
            if not r:
                continue
            ch = os.read(fd, 1).decode(errors='ignore')
            if ch in ('\x03', '\x04'):      # Ctrl-C, Ctrl-D
                break
            node.on_key(ch.lower() if ch.isalpha() else ch)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def main():
    if not sys.stdin.isatty():
        print('teleop_override needs a terminal (run it with ros2 run in its own window)')
        raise SystemExit(1)
    rclpy.init()
    node = TeleopOverride()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    print(HELP)
    stop = threading.Event()
    try:
        read_keys(node, stop)
    finally:
        stop.set()
        if node.ctl.engaged:
            node.ctl.stop()
            print('\r\nquitting with control still yours: the dog stays stopped and the mission '
                  'paused. Run teleop_override again and press r or n to hand back.')
        node.destroy_node()
        rclpy.try_shutdown()
