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
  max_frames one per input (default 0). An on-demand input is unsubscribed again as soon as this
             many messages arrived in a pull (0 = only when the pull time runs out). Real dog
             2026-11-24: a 2 s image-mode pull (~0.6 MB x 15-30 Hz) left /imu/data with gaps
             up to 0.76 s and FAST-LIO diverged; 1-2 frames are all the detector needs.

  kind 'livox_custom' (lidar_once, real dog 2026-11-24): the input is the Livox CustomMsg
             (/livox/lidar, the one FAST-LIO reads). It is subscribed raw (no Python decoding of
             the 20k-point message): the bytes are republished unchanged on raw_outputs[i] for
             FAST-LIO, and decoded with numpy into a PointCloud2 (x y z intensity, livox frame)
             on outputs[i] for our nodes. The LiDAR then crosses the NUC link once instead of
             twice (/livox/lidar for FAST-LIO and /livox/points for the relay, ~30 Mbit/s each).
  raw_outputs  one per input ('' = none): livox_custom only

  kind 'colour' (drone aim, caven 2026-11-24): a colour camera, sensor_msgs/Image or
             CompressedImage (topic ending 'compressed'), republished as a JPEG CompressedImage,
             shrunk by `stride` (2 = half width and height) and at most max_rate Hz. Meant
             on_demand with its own trigger (triggers[i]): drone_launch asks for it only while
             it aims in the final cell, so no colour image crosses the NUC link during the run.
  triggers   one per input ('' = trigger_topic): the Float32 topic that starts that input's pull
"""

from types import SimpleNamespace
import numpy as np


def colour_jpeg(msg, stride=1, quality=80):
    """JPEG bytes of a sensor_msgs Image or CompressedImage, every stride-th pixel kept."""
    import cv2
    if hasattr(msg, 'format'):
        img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
    else:
        ch = 1 if msg.encoding in ('mono8', '8UC1') else 3
        img = np.frombuffer(bytes(msg.data), np.uint8).reshape(
            msg.height, msg.step)[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
        if msg.encoding in ('rgb8', 'RGB8'):
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if img is None:
        return None
    stride = max(1, int(stride))
    if stride > 1:
        img = cv2.resize(img, (img.shape[1] // stride, img.shape[0] // stride),
                         interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    return buf.tobytes() if ok else None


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


def _align(off, n, base=4):
    """CDR alignment: n-byte values sit at multiples of n counted from the data start (after
    the 4-byte encapsulation header)."""
    r = (off - base) % n
    return off + (n - r if r else 0)


LIVOX_POINT = np.dtype({'names': ['offset_time', 'x', 'y', 'z', 'reflectivity', 'tag', 'line'],
                        'formats': ['<u4', '<f4', '<f4', '<f4', 'u1', 'u1', 'u1'],
                        'offsets': [0, 4, 8, 12, 16, 17, 18], 'itemsize': 20})


def parse_livox_custom(buf):
    """(sec, nanosec, frame_id, points) from a CDR-serialized livox_ros_driver2/CustomMsg.

    points: a structured array with LIVOX_POINT fields. Layout: std_msgs/Header (int32 sec,
    uint32 nanosec, string frame_id), uint64 timebase, uint32 point_num, uint8 lidar_id,
    uint8[3] rsvd, CustomPoint[] points (uint32 offset_time, float32 x y z, uint8 reflectivity
    tag line: 19 bytes, padded to 20 between elements). Only little-endian CDR."""
    b = memoryview(buf)
    if len(b) < 4 or b[1] not in (1, 3):
        raise ValueError('not little-endian CDR')
    sec, nsec = np.frombuffer(b, '<i4', 1, 4)[0], np.frombuffer(b, '<u4', 1, 8)[0]
    n = int(np.frombuffer(b, '<u4', 1, 12)[0])
    frame = bytes(b[16:16 + n]).split(b'\0', 1)[0].decode('utf-8', 'replace')
    off = _align(16 + n, 8) + 8                 # timebase
    off = _align(off, 4) + 4 + 1 + 3            # point_num, lidar_id, rsvd
    off = _align(off, 4)
    count = int(np.frombuffer(b, '<u4', 1, off)[0])
    off += 4
    if count == 0:
        return int(sec), int(nsec), frame, np.zeros(0, LIVOX_POINT)
    need = off + 20 * (count - 1) + 19
    if len(b) < need:
        raise ValueError(f'CustomMsg truncated: {len(b)} < {need} bytes for {count} points')
    data = bytes(b[off:need]) + b'\0'        # last element has no padding
    return int(sec), int(nsec), frame, np.frombuffer(data, LIVOX_POINT, count)


def livox_cloud_bytes(pts):
    """x y z intensity float32 rows (16 bytes per point) of the non-zero points."""
    xyz = np.column_stack([pts['x'], pts['y'], pts['z']]).astype(np.float32)
    keep = np.isfinite(xyz).all(axis=1) & (np.abs(xyz).sum(axis=1) > 1e-6)
    out = np.empty((int(keep.sum()), 4), np.float32)
    out[:, :3] = xyz[keep]
    out[:, 3] = pts['reflectivity'][keep]
    return out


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
    from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                           qos_profile_sensor_data)
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2, PointField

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
            self.declare_parameter('max_frames', [0])
            self.declare_parameter('raw_outputs', [''])
            self.declare_parameter('triggers', [''])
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
            frames = [int(v) for v in per_input('max_frames', 0)]
            raws = per_input('raw_outputs', '')
            trigs = [t or self.get_parameter('trigger_topic').value
                     for t in per_input('triggers', '')]
            self.demand = []
            assert len(outs) == n, 'one output per input'
            self.counts = {}
            for i, (src, dst) in enumerate(zip(ins, outs)):
                pub = self.create_publisher(
                    CompressedImage if kinds[i] == 'colour' else PointCloud2, dst,
                    qos_profile_sensor_data)
                cfg = {'pub': pub, 'stride': int(strides[i]), 'range': float(ranges[i]),
                       'period': 1.0 / float(rates[i]) if float(rates[i]) > 0 else 0.0,
                       'last': None, 'src': src, 'kind': kinds[i]}
                cfg['type'] = Image if cfg['kind'] == 'depth_image' else PointCloud2
                cfg['cb'] = self.image_cb if cfg['kind'] == 'depth_image' else self.cb
                cfg['frames'], cfg['got'], cfg['raw'] = max(0, frames[i]), 0, False
                cfg['trigger'] = trigs[i]
                if cfg['kind'] == 'colour':
                    cfg['type'] = CompressedImage if src.endswith('compressed') else Image
                    cfg['cb'] = self.colour_cb
                if cfg['kind'] == 'livox_custom':
                    from livox_ros_driver2.msg import CustomMsg
                    cfg.update(type=CustomMsg, cb=self.livox_cb, raw=True, raw_pub=None)
                    if raws[i]:
                        # RELIABLE: FAST-LIO subscribes with a plain depth (reliable), which never
                        # matches a best-effort publisher (real dog 2026-11-24: no odometry, so
                        # Nav2 never came up). A reliable publisher serves both kinds.
                        cfg['raw_pub'] = self.create_publisher(
                            CustomMsg, raws[i], QoSProfile(
                                depth=5, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.VOLATILE,
                                history=HistoryPolicy.KEEP_LAST))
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
                                             qos_profile_sensor_data, raw=cfg['raw'])
                per_pull = f', {cfg["frames"]} frames per pull'
                self.get_logger().info(
                    f'{src} ({cfg["kind"]}) -> {dst} (stride {cfg["stride"]}, max_range '
                    f'{cfg["range"]} m, max_rate {rates[i]} Hz'
                    f'{", on demand" if demand[i] else ""}'
                    f'{per_pull if demand[i] and cfg["frames"] else ""}'
                    f'{f", raw copy on {raws[i]}" if raws[i] else ""})')
            if self.demand:
                from std_msgs.msg import Float32
                for t in sorted({c['trigger'] for c in self.demand}):
                    self.create_subscription(Float32, t,
                                             lambda m, t=t: self.on_trigger(m, t), 10)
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

        def on_trigger(self, msg, topic=None):
            topic = topic or self.get_parameter('trigger_topic').value
            until = self.mono() + max(0.3, min(5.0, float(msg.data)))
            self.get_logger().info(f'pull: {float(msg.data):.1f} s')
            for c in self.demand:
                if c['trigger'] != topic:
                    continue
                c['until'] = until
                c['got'] = 0
                c['last'] = None
                if c['sub'] is None:
                    c['sub'] = self.create_subscription(
                        c['type'], c['src'], lambda m, c=c: c['cb'](m, c),
                        qos_profile_sensor_data, raw=c['raw'])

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

        def counted(self, c):
            """An on-demand input with max_frames: count this message, and drop the
            subscription as soon as the pull has its frames (False: drop this message)."""
            if not c['frames'] or c not in self.demand:
                return True
            if c['sub'] is None or c['got'] >= c['frames']:
                return False                            # a late one after the pull ended
            c['got'] += 1
            if c['got'] >= c['frames']:
                c['until'] = 0.0
                self.destroy_subscription(c['sub'])
                c['sub'] = None
            return True

        def livox_cb(self, raw, c):
            self.counts[c['src']][0] += 1
            if c['raw_pub'] is not None:
                try:
                    c['raw_pub'].publish(raw)           # serialized bytes, unchanged
                except TypeError:                       # an rclpy without raw publish
                    from rclpy.serialization import deserialize_message
                    c['raw_pub'].publish(deserialize_message(raw, c['type']))
            try:
                sec, nsec, frame, pts = parse_livox_custom(raw)
            except (ValueError, IndexError) as e:
                self.get_logger().warn(f'{c["src"]}: {e}', throttle_duration_sec=30.0)
                return
            rows = livox_cloud_bytes(pts)
            out = PointCloud2()
            out.header.stamp.sec, out.header.stamp.nanosec = sec, nsec
            out.header.frame_id = frame
            out.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                          for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
            out.is_bigendian, out.point_step = False, 16
            out.height, out.width = 1, int(len(rows))
            out.row_step = 16 * out.width
            out.is_dense = True
            out.data = rows.tobytes()
            c['pub'].publish(out)
            self.counts[c['src']][1] += 1

        def cb(self, msg, c):
            if c['period']:
                now = self.get_clock().now().nanoseconds * 1e-9
                if c['last'] is not None and now - c['last'] < c['period'] * 0.95:
                    return
            if not self.counted(c):
                return
            self.counts[c['src']][0] += 1
            if c['period']:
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

        def colour_cb(self, msg, c):
            if not self.counted(c):
                return
            self.counts[c['src']][0] += 1
            if c['period']:
                now = self.mono()
                if c['last'] is not None and now - c['last'] < c['period'] * 0.95:
                    return
                c['last'] = now
            if hasattr(msg, 'format') and c['stride'] <= 1:
                c['pub'].publish(msg)                   # already a JPEG: pass it on
                self.counts[c['src']][1] += 1
                return
            try:
                data = colour_jpeg(msg, c['stride'])
            except Exception as e:                      # noqa: BLE001
                self.get_logger().warn(f'{c["src"]}: {e!r}', throttle_duration_sec=30.0)
                return
            if data is None:
                return
            out = CompressedImage()
            out.header, out.format, out.data = msg.header, 'jpeg', data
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
            if c['K'] is None:
                self.counts[c['src']][0] += 1
                self.get_logger().warn(f'{c["src"]}: a frame but no camera_info yet: dropped',
                                       throttle_duration_sec=10.0)
                return                                  # no intrinsics yet
            if c['period']:
                # the rate cap before the pull's frame count: a frame dropped here must not use
                # up the pull (real dog 25 Nov: 2 frames per pull at max_rate 5 Hz, the second
                # arrived within 0.2 s, counted, then dropped: every snapshot got 1 cloud)
                now = self.get_clock().now().nanoseconds * 1e-9
                if c['last'] is not None and now - c['last'] < c['period'] * 0.95:
                    return
            if not self.counted(c):
                return
            self.counts[c['src']][0] += 1
            if c['period']:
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
