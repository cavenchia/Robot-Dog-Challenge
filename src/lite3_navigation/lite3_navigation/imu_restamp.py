"""Re-time the dog's body IMU (/imu/data) so FAST-LIO can use it instead of the Livox IMU.

Real dog, 2026-11-21: /livox/imu reached the VC at 5-20 Hz with gaps up to 3.6 s and about
1.3 s late (a backlog on the lab side), so FAST-LIO diverged within seconds, also inside the maze.
At the same time /imu/data, the body IMU on the same bridge, arrived at a steady 200 Hz with gaps
under 10 ms. Its frame is base_link (gravity +9.77 on z when standing), but its header stamps count
from the dog's boot (~2000 s), not wall-clock time, so FAST-LIO could not line them up with the
LiDAR. This node stamps each message with its arrival time minus a fixed `latency` and republishes
it; the steady arrival makes that accurate to a few ms.

  input   /imu/data
  output  /lite3_nav/imu_restamped
  latency 0.005 (s)
"""


def restamp_ns(now_ns, latency_s, last_ns):
    """Arrival time minus latency, nudged forward so stamps strictly increase."""
    t = now_ns - int(latency_s * 1e9)
    if last_ns is not None and t <= last_ns:
        t = last_ns + 1000      # 1 us later: FAST-LIO drops IMU samples that go backwards
    return t


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import Imu

    class ImuRestamp(Node):
        def __init__(self):
            super().__init__('imu_restamp')
            self.declare_parameter('input', '/imu/data')
            self.declare_parameter('output', '/lite3_nav/imu_restamped')
            self.declare_parameter('latency', 0.005)
            gp = lambda n: self.get_parameter(n).value  # noqa: E731
            self.latency = float(gp('latency'))
            self.last = None
            # RELIABLE: FAST-LIO subscribes with the default (reliable) QoS; a best-effort publisher
            # never connected to it ("incompatible QoS", real dog 2026-11-21). Depth covers ~1 s.
            self.pub = self.create_publisher(Imu, gp('output'), QoSProfile(
                depth=200, reliability=ReliabilityPolicy.RELIABLE))
            self.create_subscription(Imu, gp('input'), self.cb, qos_profile_sensor_data)
            self.get_logger().info(f'{gp("input")} -> {gp("output")}, stamped on arrival '
                                   f'- {self.latency * 1000:.0f} ms')

        def cb(self, msg):
            self.last = restamp_ns(self.get_clock().now().nanoseconds, self.latency, self.last)
            msg.header.stamp = Time(nanoseconds=self.last).to_msg()
            self.pub.publish(msg)

    rclpy.init()
    node = ImuRestamp()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
