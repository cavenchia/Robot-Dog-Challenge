"""Run ONLY the STAIRS function (stairs.py), with no detector, Nav2 or crossing_manager goal.

Use it when the dog is already squared up in front of the stairs (about 0.45 m from the first
step, facing them) and you just want to test your STAIRS code on the real legs.

    source ~/ros2_ws/install/setup.bash
    python3 -m lite3_obstacle_crossing.stairs_direct          # drives /nav_cmd_vel (robot.launch.py)
    python3 -m lite3_obstacle_crossing.stairs_direct --cmd-vel /cmd_vel   # if the stack is NOT running

It needs the robot's drivers (tf odom -> base_link, /imu/data, /cmd_vel, /simple_cmd) and the
dog in auto mode (lite3_auto). It does not need the crossing launch. Ctrl-C stops it, and the
remote in manual is the real emergency stop.

What it borrows from crossing_manager: drive_straight (for run.walk). Everything else is a
small stand-in, so the STAIRS code sees the same `run` it sees in a real crossing.
"""
import math
import os
import sys
import threading
import time
from types import SimpleNamespace

import rclpy
import tf2_ros
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Imu
from transfer_interfaces.msg import MotionSimpleCMD

from . import lite3_commands as cmds
from .crossing_manager import Aborted, CrossingManager, Retryable
from .geometry import quat_to_roll_pitch
from .ros_utils import lookup_xyyaw, simple_cmd_qos, velocity_qos
from .stairs import STAIRS, StairsRun


class DirectManager(Node):
    """Just enough of CrossingManager for StairsRun."""

    # the same straight-drive routine the real crossing uses (stall + tilt checks)
    drive_straight = CrossingManager.drive_straight

    def __init__(self, cmd_topic='/nav_cmd_vel'):
        super().__init__('stairs_direct')
        self.p = {
            'global_frame': 'map', 'odom_frame': 'odom', 'robot_frame': 'base_link',
            'cross_timeout_factor': 3.0, 'cross_timeout_extra': 10.0, 'cmd_rate': 20.0,
            'heading_kp': 1.0, 'lateral_kp': 0.5, 'max_correction_wz': 0.25,
            'max_correction_vy': 0.05, 'max_tilt_deg': 35.0, 'stall_time': 8.0,
            'stall_progress': 0.02, 'settle_time': 1.0, 'gait_switch_wait': 1.5,
        }
        self.map = None
        self.cross_type = 'stairs'      # drive_straight skips its wall-at-the-nose check
        self.tilt = (0.0, 0.0)
        self.imu_seen = False
        self.current_gait = None
        self.last_along = 0.0
        self.state = 'IDLE'
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, velocity_qos(False))
        self.simple_pub = self.create_publisher(MotionSimpleCMD, '/simple_cmd', simple_cmd_qos())
        self.create_subscription(Imu, '/imu/data', self.on_imu, 50)

    def on_imu(self, msg):
        q = msg.orientation
        self.tilt = quat_to_roll_pitch(q.x, q.y, q.z, q.w)
        self.imu_seen = True

    # --- what StairsRun calls ------------------------------------------------------
    def robot(self, frame):
        return lookup_xyyaw(self.tf_buffer, frame, self.p['robot_frame'])

    def set_state(self, s, gh=None, progress=0.0):
        if s != self.state:
            self.get_logger().info(f'state {self.state} -> {s}')
        self.state = s

    def send_vel(self, vx=0.0, vy=0.0, wz=0.0):
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(wz)
        self.cmd_pub.publish(t)

    def check_cancel(self, gh):
        if not rclpy.ok():
            raise Aborted('shutdown (Ctrl-C)')

    def hold(self, seconds, gh):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.check_cancel(gh)
            self.send_vel()
            time.sleep(1.0 / self.p['cmd_rate'])

    def switch_gait(self, name, gh):
        self.set_state(f'SWITCH_GAIT:{name}', gh)
        self.hold(self.p['settle_time'], gh)
        if not cmds.wait_for_subscriber(self.simple_pub, 3.0, self.get_logger(), self):
            raise Aborted('/simple_cmd has no subscriber, gait not sent')
        self.get_logger().info(f'/simple_cmd {name}')
        self.simple_pub.publish(cmds.simple_cmd(MotionSimpleCMD, cmds.GAITS[name]))
        self.current_gait = name
        self.hold(self.p['gait_switch_wait'] / 2, gh)
        self.send_auto()        # a gait change may drop auto mode: ask for it again
        self.hold(self.p['gait_switch_wait'] / 2, gh)

    def send_code(self, code, label):
        if not cmds.wait_for_subscriber(self.simple_pub, 3.0, self.get_logger(), self):
            raise Aborted('/simple_cmd has no subscriber, command not sent')
        self.get_logger().info(f'/simple_cmd {label} ({hex(code)})')
        self.simple_pub.publish(cmds.simple_cmd(MotionSimpleCMD, code))

    def quick_switch_gait(self, name, gh, gap):
        """Gait change with only a short zero-velocity gap, then straight on."""
        self.set_state(f'SWITCH_GAIT:{name} (gap {gap:.2f}s)', gh)
        self.hold(gap / 2, gh)
        self.get_logger().info(f'/simple_cmd {name}')
        self.simple_pub.publish(cmds.simple_cmd(MotionSimpleCMD, cmds.GAITS[name]))
        self.current_gait = name
        self.hold(gap / 2, gh)

    def send_auto(self):
        if cmds.wait_for_subscriber(self.simple_pub, 3.0, self.get_logger(), self):
            self.get_logger().info('/simple_cmd auto mode (lite3_auto)')
            self.simple_pub.publish(cmds.simple_cmd(MotionSimpleCMD, cmds.AUTO_MODE))


def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)
    topic = '/nav_cmd_vel'
    if '--cmd-vel' in args:
        topic = args[args.index('--cmd-vel') + 1]
    from . import stairs as S
    for flag, attr, conv in (('--up-speed', 'UP_SPEED', float), ('--top-speed', 'TOP_SPEED', float),
                             ('--down-speed', 'DOWN_SPEED', float), ('--gait-up', 'GAIT_UP', str),
                             ('--gait-down', 'GAIT_DOWN', str), ('--gap', 'SWITCH_GAP_S', float),
                             ('--top-pause', 'TOP_PAUSE', float), ('--ai-speed', 'AI_SPEED', float),
                             ('--ai-exit-m', 'AI_EXIT_M', float)):
        if flag in args:
            setattr(S, attr, conv(args[args.index(flag) + 1]))
    if '--no-ai' in args:
        S.USE_AI = False
    print('STAIRS settings:', {k: getattr(S, k) for k in (
        'USE_AI', 'AI_SPEED', 'UP_SPEED', 'TOP_SPEED', 'DOWN_SPEED', 'GAIT_UP', 'GAIT_DOWN', 'SWITCH_GAP_S', 'TOP_PAUSE')})
    rclpy.init()
    cm = DirectManager(topic)
    cm.get_logger().info(f'driving {topic} (the lab twist_mux navigation input -> /cmd_vel -> dog)')
    ex = SingleThreadedExecutor()
    ex.add_node(cm)
    threading.Thread(target=ex.spin, daemon=True).start()
    log = cm.get_logger()
    code = 0
    try:
        log.info('waiting for odometry and the IMU...')
        t0 = time.monotonic()
        while not cm.imu_seen:
            if time.monotonic() - t0 > 15.0:
                log.error('no /imu/data after 15 s: start the launch (lite3_deploy --robot --launch live)')
                code = 2
                return code
            time.sleep(0.1)
        t1 = time.monotonic()
        while cm.robot('odom') is None and time.monotonic() - t1 < 5.0:
            time.sleep(0.1)
        if cm.robot('odom') is None:
            log.warn('no odom TF (launch not running?): distances are counted from the speed commands')
        r, p = cm.tilt
        log.info(f'tilt now: roll {math.degrees(r):+.1f} pitch {math.degrees(p):+.1f} deg')
        log.warn('STAIRS starts in 5 s. Dog squared up in front of the stairs, remote in '
                 'hand. Ctrl-C to cancel.')
        cm.hold(4.0, None)
        cm.send_auto()
        cm.hold(1.0, None)
        obstacle = SimpleNamespace(entry_step_height=0.15, depth=0.6)
        STAIRS(StairsRun(cm, None, obstacle, []))
        log.info('STAIRS returned: finished. Standing, back to flat_slow.')
        cm.send_vel()
        cm.switch_gait('flat_slow', None)
    except Retryable as e:
        log.warn(f'STAIRS asked for a retry: {e}')
        code = 1
    except Aborted as e:
        log.error(f'STAIRS stopped: {e}')
        code = 1
    except KeyboardInterrupt:
        log.warn('Ctrl-C')
        code = 1
    finally:
        for _ in range(5):
            try:
                cm.send_vel()
            except Exception:
                break
            time.sleep(0.05)
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(code)      # skip rclpy's noisy shutdown (it aborted on exit)
    return code


if __name__ == '__main__':
    sys.exit(main())
