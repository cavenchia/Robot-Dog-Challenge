"""ai_gait_test: first try of the AI gait on the real dog, on FLAT FLOOR, AWAY FROM THE STAIRS.

    ros2 run lite3_obstacle_crossing ai_gait_test                 # asks you to type AI first
    ros2 run lite3_obstacle_crossing ai_gait_test --ros-args -p speed:=0.05 -p seconds:=2.0
    ros2 run lite3_obstacle_crossing ai_gait_test --ros-args -p exit_only:=true   # recovery

Sequence: stand still -> Enter AI (0x21010528) -> stand 3 s -> walk forward `speed` m/s for
`seconds` s -> stand -> Exit AI (0x2101052B) -> stand 2 s -> auto mode -> flat_slow. It prints
how far odometry says the dog moved, which tells you whether cmd_vel drives the dog in AI.

Only Enter AI and Exit AI are ever sent. Never use the AI sub-modes on the remote (jump etc.):
banned by the course staff and they can wreck the robot. Ctrl-C at any point stops the dog and
sends Exit AI. The remote stays the real emergency stop. AI only works once the TA has unlocked
it for unit 07: if nothing happens on Enter AI, it isn't unlocked yet.

Needs the lab base layer (driver + twist_mux). Our stack can be running or not; this publishes
to /nav_cmd_vel (the lab twist_mux navigation input) by default.
"""
import math
import sys
import time

import rclpy
import tf2_ros
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu

from transfer_interfaces.msg import MotionSimpleCMD

from . import lite3_commands as cmds
from .geometry import quat_to_roll_pitch
from .ros_utils import init_keep_context_on_signal, lookup_xyyaw, simple_cmd_qos, velocity_qos

MAX_SPEED = 0.15
MAX_SECONDS = 4.0


def main():
    init_keep_context_on_signal()
    node = Node('ai_gait_test')
    P = node.declare_parameter
    P('speed', 0.08)
    P('seconds', 2.0)
    P('cmd_vel_topic', '/nav_cmd_vel')
    P('imu_topic', '/imu/data')
    P('odom_frame', 'odom')
    P('robot_frame', 'base_link')
    P('flat_gait_code', cmds.GAITS['flat_slow'])
    P('yes', False)                 # skip the "type AI" prompt
    P('exit_only', False)           # only send Exit AI + auto mode + flat (dog stuck in AI)
    gp = lambda n: node.get_parameter(n).value  # noqa: E731
    speed = max(0.0, min(float(gp('speed')), MAX_SPEED))
    seconds = max(0.0, min(float(gp('seconds')), MAX_SECONDS))
    log = node.get_logger()
    cmd = node.create_publisher(Twist, gp('cmd_vel_topic'), velocity_qos(False))
    simple = node.create_publisher(MotionSimpleCMD, '/simple_cmd', simple_cmd_qos())
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)
    tilt = {'v': None}

    def on_imu(m):
        q = m.orientation
        tilt['v'] = quat_to_roll_pitch(q.x, q.y, q.z, q.w)
    node.create_subscription(Imu, gp('imu_topic'), on_imu, 10)
    state = {'in_ai': False}

    def spin_for(sec, vx=0.0):
        t = Twist()
        t.linear.x = float(vx)
        end = time.monotonic() + sec
        nxt = 0.0
        while time.monotonic() < end:
            if time.monotonic() >= nxt:          # 20 Hz, however fast the IMU spins us
                cmd.publish(t)
                nxt = time.monotonic() + 0.05
            rclpy.spin_once(node, timeout_sec=0.05)

    def send(code, label):
        log.info(f'/simple_cmd {label} ({hex(code)})')
        simple.publish(cmds.simple_cmd(MotionSimpleCMD, code))

    def leave_ai():
        spin_for(0.5)
        send(cmds.AI_EXIT, 'EXIT AI')
        state['in_ai'] = False
        spin_for(2.0)
        send(cmds.AUTO_MODE, 'auto mode')
        spin_for(0.5)
        send(int(gp('flat_gait_code')), 'flat_slow gait')
        spin_for(1.5)

    code = 0
    try:
        spin_for(1.0)
        if not cmds.wait_for_subscriber(simple, 5.0, log, node):
            log.error('no robot driver on /simple_cmd: start the lab launch first')
            return 1
        if gp('exit_only'):
            state['in_ai'] = True
            leave_ai()
            log.info('done: Exit AI, auto mode and flat_slow sent')
            return 0
        if tilt['v'] is None:
            log.warn(f'no IMU on {gp("imu_topic")}: cannot check the dog stands level')
        else:
            r, p = (math.degrees(a) for a in tilt['v'])
            if max(abs(r), abs(p)) > 5.0:
                log.error(f'dog not level (roll {r:+.1f}, pitch {p:+.1f} deg): stand it on flat '
                          'floor, away from the stairs')
                return 1
        print(f'\nAI gait test: Enter AI, walk {speed:.2f} m/s for {seconds:.1f} s '
              f'(~{speed * seconds:.2f} m), Exit AI.\n'
              '  - dog STANDING on flat floor, >= 2 m clear in front, NOT near the stairs\n'
              '  - remote in hand (manual = emergency stop); never touch AI sub-modes on it\n'
              '  - Ctrl-C at any time stops and sends Exit AI\n', flush=True)
        if not gp('yes'):
            if input('Type AI and Enter to start: ').strip().upper() != 'AI':
                log.info('not started')
                return 0
        start = lookup_xyyaw(buf, gp('odom_frame'), gp('robot_frame'))
        spin_for(1.0)
        state['in_ai'] = True       # before sending: Ctrl-C from here on always exits
        send(cmds.AI_ENTER, 'ENTER AI')
        log.info('standing 3 s in AI: watch the dog')
        spin_for(3.0)
        log.info(f'walking {speed:.2f} m/s for {seconds:.1f} s')
        spin_for(seconds, speed)
        spin_for(1.0)
        end = lookup_xyyaw(buf, gp('odom_frame'), gp('robot_frame'))
        leave_ai()
        if start and end:
            moved = math.hypot(end[0] - start[0], end[1] - start[1])
            log.info(f'odometry: moved {moved:.2f} m for {speed * seconds:.2f} m commanded')
            if moved < 0.3 * speed * seconds:
                log.warn('it barely moved: cmd_vel may not drive the AI gait (or AI not '
                         'unlocked). Tell the stairs thread before using stairs_ai.')
        else:
            log.warn('no odometry TF: judge the distance by eye')
        log.info('done')
    except KeyboardInterrupt:
        log.warn('Ctrl-C: stopping and leaving AI')
        code = 1
    finally:
        try:
            if state['in_ai']:
                leave_ai()
            else:
                spin_for(0.3)
        except Exception as e:      # noqa: BLE001
            print(f'could not send Exit AI ({e}): use the remote / lite3_manual', file=sys.stderr)
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
