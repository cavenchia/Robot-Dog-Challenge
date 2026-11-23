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
  kinds      one per input: 'cloud' (default, a PointCloud2) or 'depth_image' (a 16UC1 mm or
             32FC1 m sensor_msgs/Image, e.g. /camera/depth/image_raw, ~0.6 MB instead of the
             3.8 MB cloud). A depth image is projected to a PointCloud2 on the VC with the
             intrinsics from its camera_info (the sibling topic, or camera_infos), in the image's
             own (optical) frame, every stride-th row and column, max_range applied
  camera_infos  one per input ('' = <image topic's namespace>/camera_info)
"""

from types import SimpleNamespace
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


def depth_image_xyz(data, width, height, step, encoding, K, stride=1, max_range=0.0):
    """N x 3 float32 points (optical frame: x right, y down, z forward) from a depth image.

    data: raw bytes, encoding '16UC1'/'mono16' (mm) or '32FC1' (m), step: bytes per row,
    K: the 3x3 intrinsics row-major (camera_info.k). Zero, NaN and out-of-range pixels are
    dropped; every stride-th row and column is kept."""
    stride = max(1, int(stride))
    enc = encoding.lower()
    if enc in ('16uc1', 'mono16'):
        img = np.frombuffer(data, np.uint16, count=height * step // 2).reshape(height, step // 2)
        z = img[::stride, :width:stride].astype(np.float32) / 1000.0
    elif enc == '32fc1':
        img = np.frombuffer(data, np.float32, count=height * step // 4).reshape(height, step // 4)
        z = img[::stride, :width:stride].astype(np.float32)
    else:
        raise ValueError(f'depth encoding {encoding} not supported')
    fx, cx, fy, cy = float(K[0]), float(K[2]), float(K[4]), float(K[5])
    v, u = np.mgrid[0:height:stride, 0:width:stride]
    keep = np.isfinite(z) & (z > 0)
    if max_range and max_range > 0:
        keep &= z <= max_range
    z, u, v = z[keep], u[keep].astype(np.float32), v[keep].astype(np.float32)
    return np.column_stack([(u - cx) * z / fx, (v - cy) * z / fy, z]).astype(np.float32)


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField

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
            self.declare_parameter('kinds', [''])
            self.declare_parameter('camera_infos', [''])
            self.declare_parameter('warmup_s', 1.5)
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
            kinds = [k or 'cloud' for k in per_input('kinds', 'cloud')]
            infos = per_input('camera_infos', '')
            self.demand = []
            assert len(outs) == n, 'one output per input'
            self.counts = {}
            for i, (src, dst) in enumerate(zip(ins, outs)):
                pub = self.create_publisher(PointCloud2, dst, qos_profile_sensor_data)
                cfg = {'pub': pub, 'stride': int(strides[i]), 'range': float(ranges[i]),
                       'period': 1.0 / float(rates[i]) if float(rates[i]) > 0 else 0.0,
                       'last': None, 'src': src, 'kind': kinds[i]}
                cfg['type'] = Image if cfg['kind'] == 'depth_image' else PointCloud2
                cfg['cb'] = self.image_cb if cfg['kind'] == 'depth_image' else self.cb
                if cfg['kind'] == 'depth_image':
                    # the intrinsics: small, subscribed until the first one arrives
                    info = infos[i] or src.rsplit('/', 1)[0] + '/camera_info'
                    cfg['K'] = None
                    cfg['info_sub'] = self.create_subscription(
                        CameraInfo, info, lambda m, c=cfg: self.info_cb(m, c),
                        qos_profile_sensor_data)
                self.counts[src] = [0, 0]
                if demand[i]:
                    cfg.update(sub=None, until=0.0)
                    self.demand.append(cfg)
                else:
                    self.create_subscription(cfg['type'], src,
                                             lambda m, c=cfg: c['cb'](m, c),
                                             qos_profile_sensor_data)
                self.get_logger().info(
                    f'{src} ({cfg["kind"]}) -> {dst} (stride {cfg["stride"]}, max_range '
                    f'{cfg["range"]} m, max_rate {rates[i]} Hz'
                    f'{", on demand" if demand[i] else ""})')
            if self.demand:
                from std_msgs.msg import Float32
                self.create_subscription(Float32, self.get_parameter('trigger_topic').value,
                                         self.on_trigger, 10)
                self.create_timer(0.1, self.expire)
                # one short pull 5 s after start, so the first real snapshot is not lost to
                # discovery of the source (D tr98 / tr100: snapshot 1 "0 clouds" in every run,
                # even with the detector's own subscription kept). 0 turns it off
                w = float(self.get_parameter('warmup_s').value)
                if w > 0:
                    self.warm = self.create_timer(5.0, lambda w=w: self.warm_up(w))
            self.create_timer(30.0, self.report)

        def mono(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_trigger(self, msg):
            until = self.mono() + max(0.3, min(5.0, float(msg.data)))
            for c in self.demand:
                c['until'] = until
                if c['sub'] is None:
                    c['sub'] = self.create_subscription(
                        c['type'], c['src'], lambda m, c=c: c['cb'](m, c),
                        qos_profile_sensor_data)

        def warm_up(self, w):
            self.destroy_timer(self.warm)
            self.get_logger().info(f'on-demand inputs: one {w:.1f} s warm-up pull')
            m = SimpleNamespace(data=w)
            self.on_trigger(m)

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

        def info_cb(self, msg, c):
            if c['K'] is None and msg.k[0] > 0:
                c['K'] = list(msg.k)
                self.get_logger().info(f'{c["src"]}: intrinsics fx {msg.k[0]:.1f} '
                                       f'cx {msg.k[2]:.1f} fy {msg.k[4]:.1f} cy {msg.k[5]:.1f}')
                self.destroy_subscription(c['info_sub'])
                c['info_sub'] = None

        def image_cb(self, msg, c):
            self.counts[c['src']][0] += 1
            if c['K'] is None:
                return                                  # no intrinsics yet
            if c['period']:
                now = self.get_clock().now().nanoseconds * 1e-9
                if c['last'] is not None and now - c['last'] < c['period'] * 0.95:
                    return
                c['last'] = now
            try:
                xyz = depth_image_xyz(bytes(msg.data), msg.width, msg.height, msg.step,
                                      msg.encoding, c['K'], c['stride'], c['range'])
            except ValueError as e:
                self.get_logger().warn(str(e), throttle_duration_sec=30.0)
                return
            out = PointCloud2()
            out.header = msg.header
            out.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                          for i, n in enumerate('xyz')]
            out.is_bigendian, out.point_step = False, 12
            out.height, out.width = 1, int(len(xyz))
            out.row_step = 12 * out.width
            out.is_dense = True
            out.data = xyz.tobytes()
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
