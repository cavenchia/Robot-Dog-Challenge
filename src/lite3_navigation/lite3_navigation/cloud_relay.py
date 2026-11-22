"""Fetch each big point cloud from the NUC ONCE and share it on the VC (found on the real dog).

On 2026-11-20 FAST-LIO drifted while the dog stood still whenever our stack ran, and stayed
within 1 cm for 5 min with the lab stack alone. The sensor drivers run on the NUC and reach the
VC over one 1 Gbit link (through the lab's domain bridge). Every process on the VC that subscribes
to a NUC topic gets its own copy over that link:

  /camera/depth/points  3.8 MB x ~15 Hz = 55 MB/s (440 Mbit/s) per subscriber
  /livox/points         0.44 MB x 10 Hz = 4.5 MB/s per subscriber

Our two costmaps and the collision monitor alone asked for ~1.3 Gbit/s of depth cloud. The link
and the VC's socket buffers overflowed (148k UDP RcvbufErrors since boot), and the small
/livox/imu messages FAST-LIO needs were lost with them (200 Hz with nothing running, 8 Hz with
our stack).

This node subscribes once per input and republishes on the VC, where the copies to our other
nodes stay on the machine (shared memory). It can also thin a cloud out on the way:

  stride     keep every n-th point (an organized cloud: every n-th row and column)
  max_range  drop points further than this from the sensor (m, 0 = keep all) and NaNs
  max_rate   republish at most this often (Hz, 0 = every message)

A pass-through input (stride 1, max_range 0) republishes the message as received, no copy.

  inputs  (param)  e.g. ['/livox/points', '/camera/depth/points']
  outputs (param)  e.g. ['/lite3_nav/relay/livox', '/lite3_nav/relay/camera']
  strides, max_ranges, max_rates  one per input
  on_demand  one bool per input (default all false). An on-demand input is NOT subscribed
             until a Float32 arrives on trigger_topic: then it is pulled for that many seconds
             and unsubscribed again (the depth snapshot mode, caven 2026-11-22: the depth cloud
             crosses the NUC link only during the ~2 s cell stops)
  trigger_topic  '/lite3_nav/depth_snapshot'
"""

import numpy as np


def decimate(rows, xyz, width, height, stride=1, max_range=0.0):
    """Rows (N x point_step bytes) of the points to keep.

    rows: N x point_step uint8, xyz: N x 3 float32 (same order), N = width * height.
    An organized cloud (height > 1) keeps every stride-th row and column, so the image grid
    stays even; an unorganized one keeps every stride-th point."""
    stride = max(1, int(stride))
    if stride > 1:
        if height > 1 and width * height == len(rows):
            idx = np.arange(len(rows)).reshape(height, width)[::stride, ::stride].ravel()
        else:
            idx = np.arange(0, len(rows), stride)
        rows, xyz = rows[idx], xyz[idx]
    if max_range and max_range > 0:
        d2 = np.einsum('ij,ij->i', xyz, xyz)
        keep = np.isfinite(d2) & (d2 <= max_range * max_range)
        rows = rows[keep]
    return rows


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2

    from lite3_navigation.body_crop import xyz_view

    class CloudRelay(Node):
        def __init__(self):
            super().__init__('cloud_relay')
            self.declare_parameter('inputs', ['/livox/points'])
            self.declare_parameter('outputs', ['/lite3_nav/relay/livox'])
            self.declare_parameter('strides', [1])
            self.declare_parameter('max_ranges', [0.0])
            self.declare_parameter('max_rates', [0.0])
            self.declare_parameter('on_demand', [False])
            self.declare_parameter('trigger_topic', '/lite3_nav/depth_snapshot')
            gp = lambda n: list(self.get_parameter(n).value)  # noqa: E731
            ins, outs = gp('inputs'), gp('outputs')
            n = len(ins)

            def per_input(name, default):
                v = gp(name)
                return [v[i] if i < len(v) else default for i in range(n)]

            strides = per_input('strides', 1)
            ranges = per_input('max_ranges', 0.0)
            rates = per_input('max_rates', 0.0)
            demand = [bool(v) for v in per_input('on_demand', False)]
            self.demand = []
            assert len(outs) == n, 'one output per input'
            self.counts = {}
            for i, (src, dst) in enumerate(zip(ins, outs)):
                pub = self.create_publisher(PointCloud2, dst, qos_profile_sensor_data)
                cfg = {'pub': pub, 'stride': int(strides[i]), 'range': float(ranges[i]),
                       'period': 1.0 / float(rates[i]) if float(rates[i]) > 0 else 0.0,
                       'last': None, 'src': src}
                self.counts[src] = [0, 0]
                if demand[i]:
                    cfg.update(sub=None, until=0.0)
                    self.demand.append(cfg)
                else:
                    self.create_subscription(PointCloud2, src, lambda m, c=cfg: self.cb(m, c),
                                             qos_profile_sensor_data)
                self.get_logger().info(
                    f'{src} -> {dst} (stride {cfg["stride"]}, max_range {cfg["range"]} m, '
                    f'max_rate {rates[i]} Hz{", on demand" if demand[i] else ""})')
            if self.demand:
                from std_msgs.msg import Float32
                self.create_subscription(Float32, self.get_parameter('trigger_topic').value,
                                         self.on_trigger, 10)
                self.create_timer(0.1, self.expire)
            self.create_timer(30.0, self.report)

        def mono(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_trigger(self, msg):
            until = self.mono() + max(0.3, min(5.0, float(msg.data)))
            for c in self.demand:
                c['until'] = until
                if c['sub'] is None:
                    c['sub'] = self.create_subscription(
                        PointCloud2, c['src'], lambda m, c=c: self.cb(m, c),
                        qos_profile_sensor_data)

        def expire(self):
            now = self.mono()
            for c in self.demand:
                if c['sub'] is not None and now > c['until']:
                    self.destroy_subscription(c['sub'])
                    c['sub'] = None

        def cb(self, msg, c):
            self.counts[c['src']][0] += 1
            if c['period']:
                now = self.get_clock().now().nanoseconds * 1e-9
                if c['last'] is not None and now - c['last'] < c['period'] * 0.95:
                    return
                c['last'] = now
            if c['stride'] <= 1 and c['range'] <= 0:
                c['pub'].publish(msg)                   # pass-through: no copy
                self.counts[c['src']][1] += 1
                return
            off = {f.name: f.offset for f in msg.fields}
            if not all(k in off for k in 'xyz') or msg.point_step == 0:
                return
            rows, xyz = xyz_view(msg.data, msg.point_step, [off['x'], off['y'], off['z']])
            keep = decimate(rows, xyz, msg.width, msg.height, c['stride'], c['range'])
            out = PointCloud2()
            out.header, out.fields = msg.header, msg.fields
            out.is_bigendian, out.point_step = msg.is_bigendian, msg.point_step
            out.height, out.width = 1, int(len(keep))
            out.row_step = out.point_step * out.width
            out.is_dense = c['range'] > 0 or msg.is_dense
            out.data = keep.tobytes()
            c['pub'].publish(out)
            self.counts[c['src']][1] += 1

        def report(self):
            txt = ', '.join(f'{k}: {v[0] / 30:.1f} Hz in, {v[1] / 30:.1f} Hz out'
                            for k, v in self.counts.items())
            self.get_logger().info(txt)
            for v in self.counts.values():
                v[0] = v[1] = 0

    rclpy.init()
    node = CloudRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
