"""Wait until the LiDAR's IMU arrives at full rate, then exit (robot.launch.py starts FAST-LIO after).

Found on the real dog (2026-11-21): FAST-LIO started during an IMU dip (the dog had just stood
up; /livox/imu was at 60-140 Hz with 0.3 s gaps instead of 200 Hz) and settled about a metre too
low. It never recovers by itself, so every costmap afterwards was useless ("sensor origin out of
map bounds"). FAST-LIO fixes its gravity and level from the first IMU samples, so it must not start
on a bad stream.

The gate passes once `hold` seconds in a row have had at least `min_rate` messages a second and
no gap longer than `max_gap`. After `timeout` seconds it gives up and exits anyway with a loud
warning (the operator can still Ctrl-C), so a slightly low but steady rate never blocks a run.

  topic     /livox/imu
  min_rate  180 (Hz; the Mid-360 sends 200)
  max_gap   0.05 (s)
  hold      3.0 (s)
  timeout   120 (s)
"""

import collections


def window_ok(stamps, now, hold, min_rate, max_gap):
    """True if the arrival times in `stamps` (seconds, ascending) cover the last `hold` seconds
    densely enough: >= min_rate * hold messages and no gap > max_gap, including the gap since the
    last message."""
    recent = [t for t in stamps if t >= now - hold]
    if len(recent) < min_rate * hold or not recent:
        return False
    if now - recent[-1] > max_gap or recent[0] - (now - hold) > max_gap:
        return False
    return all(b - a <= max_gap for a, b in zip(recent, recent[1:]))


def main():
    import time

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu

    class ImuGate(Node):
        def __init__(self):
            super().__init__('imu_gate')
            P = self.declare_parameter
            P('topic', '/livox/imu')
            P('min_rate', 180.0)
            P('max_gap', 0.05)
            P('hold', 3.0)
            P('timeout', 120.0)
            gp = lambda n: self.get_parameter(n).value  # noqa: E731
            self.topic = gp('topic')
            self.min_rate, self.max_gap = float(gp('min_rate')), float(gp('max_gap'))
            self.hold, self.timeout = float(gp('hold')), float(gp('timeout'))
            self.stamps = collections.deque()
            self.t0 = time.monotonic()
            self.last_log = 0.0
            self.done = None
            self.create_subscription(Imu, self.topic, self.cb, qos_profile_sensor_data)
            self.create_timer(0.5, self.check)
            self.get_logger().info(
                f'waiting for {self.topic} at >= {self.min_rate:.0f} Hz, gaps <= {self.max_gap} s, '
                f'for {self.hold:.0f} s in a row before starting FAST-LIO (timeout {self.timeout:.0f} s)')

        def cb(self, _msg):
            self.stamps.append(time.monotonic())

        def check(self):
            now = time.monotonic()
            while self.stamps and self.stamps[0] < now - 2 * self.hold:
                self.stamps.popleft()
            if window_ok(self.stamps, now, self.hold, self.min_rate, self.max_gap):
                self.get_logger().info(f'{self.topic} healthy after {now - self.t0:.0f} s: starting')
                self.done = 0
                return
            if now - self.last_log > 5.0:
                self.last_log = now
                n = sum(1 for t in self.stamps if t >= now - self.hold)
                self.get_logger().warn(
                    f'{self.topic} at {n / self.hold:.0f} Hz: not starting FAST-LIO yet. Is the dog '
                    'standing still? (it dips while the dog sits)')
            if now - self.t0 > self.timeout:
                self.get_logger().error(
                    f'{self.topic} still not healthy after {self.timeout:.0f} s: starting anyway. '
                    'Check odom stays put before driving (ROBOT_BRINGUP pre-drive checks)')
                self.done = 0

    rclpy.init()
    node = ImuGate()
    try:
        while rclpy.ok() and node.done is None:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
