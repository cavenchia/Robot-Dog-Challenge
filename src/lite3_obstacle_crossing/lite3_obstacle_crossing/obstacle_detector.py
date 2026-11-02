"""obstacle_detector: finds climbable obstacles and their entry spots in a point cloud.

Subscribes
  cloud_topics (sensor_msgs/PointCloud2) one or more clouds in any frames. The FIRST is the primary
                                          (the Gemini 335 depth cloud): it alone sets types and exact
                                          entries. The others (the Mid-360) add position-only
                                          candidates outside the camera's view, and raised clusters
                                          for /obstacles/unexplored. See process(). The older single
                                          cloud_topic parameter still works.
  /obstacle_hints (ObstacleHint)          optional camera/YOLO labels
  /obstacle_crossed (std_msgs/UInt32)     crossing_manager marks a track as crossed
  /crossing_manager/state (String)        detection pauses while a crossing is under way
Publishes
  /obstacles (ObstacleArray)              tracked obstacles in global_frame, 2 Hz
  /obstacles/markers (MarkerArray)        for RViz
  /obstacles/unexplored (ObstacleArray)   raised clusters with no entry seen yet (type
                                          "unexplored", entry_pose = cluster centre, depth/face_width
                                          = its size): mission_runner looks at them from other sides
"""

import dataclasses
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.duration import Duration
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String, UInt32
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros

from lite3_obstacle_msgs.msg import Obstacle, ObstacleArray, ObstacleHint

from .geometry import DetectorParams, detect_obstacles, quat_to_yaw
from .obstacle_types import Tracker, load_config
from .ros_utils import cloud_to_xyz, make_pose, pose_xyyaw, transform_points
from .unexplored import UnexploredTracker


class ObstacleDetector(Node):

    def __init__(self):
        super().__init__('obstacle_detector')
        d = DetectorParams()
        self.declare_parameter('cloud_topic', '/camera/depth/points')
        # several clouds: e.g. ['/camera/depth/points', '/livox/lidar']. Empty = [cloud_topic].
        self.declare_parameter('cloud_topics', [''])
        self.declare_parameter('cloud_max_age', 0.5)      # s; older clouds are skipped
        # secondary-cloud candidates inside this part of the primary camera's view are dropped:
        # [range m, half angle deg] around the robot's heading
        self.declare_parameter('primary_view', [3.0, 40.0])
        # the Mid-360 sees much further than the camera: look for obstacles out to here with it
        self.declare_parameter('secondary_max_range', 8.0)
        # drop points on the dog itself (LiDAR hits on the head/camera, legs): a box in robot_frame
        self.declare_parameter('self_filter_box', [-0.45, 0.45, -0.28, 0.28])  # xmin xmax ymin ymax
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('config_file', '')
        self.declare_parameter('max_range', 4.5)          # ignore points further from the robot
        self.declare_parameter('classify_range', 3.5)     # only trust the type closer than this
        self.declare_parameter('process_rate', 5.0)       # Hz cap on cloud processing
        self.declare_parameter('max_points', 60000)
        self.declare_parameter('confirm_count', 5)
        self.declare_parameter('track_alpha', 0.3)
        self.declare_parameter('hint_timeout', 1.0)
        for name in ('cell', 'min_raise', 'max_consider_height', 'face_band', 'profile_bin',
                     'edge_percentile', 'min_entry_width', 'max_entry_step', 'min_face_support',
                     'min_cluster_extent', 'fixed_floor_z'):
            self.declare_parameter(name, float(getattr(d, name)))
        self.declare_parameter('min_cluster_cells', d.min_cluster_cells)
        self.declare_parameter('min_bin_points', d.min_bin_points)

        gp = self.get_parameter
        self.params = DetectorParams(**{
            name: gp(name).value for name in DetectorParams.__dataclass_fields__
            if name not in ('floor_bin', 'floor_min_fraction')})
        cfg_path = gp('config_file').value
        if not cfg_path:
            raise RuntimeError('config_file parameter (obstacles.yaml) is required')
        self.config = load_config(cfg_path)
        self.global_frame = gp('global_frame').value
        self.robot_frame = gp('robot_frame').value
        self.max_range = gp('max_range').value
        self.classify_range = gp('classify_range').value
        self.min_period = 1.0 / max(0.1, gp('process_rate').value)
        self.max_points = gp('max_points').value
        self.hint_timeout = gp('hint_timeout').value
        self.tracker = Tracker(alpha=gp('track_alpha').value,
                               confirm_count=gp('confirm_count').value)
        self.unexplored = UnexploredTracker()
        self.hints = []
        self.last_proc = 0.0
        self.clouds_processed = 0
        self.tf_waits = 0                # clouds held back a tick for their TF
        topics = [t for t in gp('cloud_topics').value if t] or [gp('cloud_topic').value]
        self.cloud_topics = list(dict.fromkeys(topics))
        self.cloud_max_age = gp('cloud_max_age').value
        self.self_box = [float(v) for v in gp('self_filter_box').value]
        self.primary_view = [float(v) for v in gp('primary_view').value]
        self.secondary_max_range = gp('secondary_max_range').value
        self.latest = {}                 # topic -> (receive time, PointCloud2)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        for topic in self.cloud_topics:
            self.create_subscription(PointCloud2, topic,
                                     lambda msg, t=topic: self.on_cloud(t, msg),
                                     qos_profile_sensor_data)
        self.create_timer(self.min_period, self.process)
        self.create_subscription(ObstacleHint, '/obstacle_hints', self.on_hint, 10)
        self.create_subscription(UInt32, '/obstacle_crossed', self.on_crossed, 10)
        # don't update tracks while the dog is on or right at an obstacle (tilted, too close)
        self.paused = False
        self.create_subscription(String, '/crossing_manager/state', self.on_manager_state, 10)
        self.pub = self.create_publisher(ObstacleArray, '/obstacles', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/obstacles/markers', 10)
        self.unexplored_pub = self.create_publisher(ObstacleArray, '/obstacles/unexplored', 10)
        self.create_timer(0.5, self.publish)
        self.get_logger().info(
            f'listening on {self.cloud_topics}, tracking in {self.global_frame}, '
            f'types: {[t.name for t in self.config.types]}')

    def on_hint(self, msg):
        self.hints.append((time.monotonic(), msg))
        self.hints = [(t, h) for t, h in self.hints if time.monotonic() - t < self.hint_timeout]

    def on_manager_state(self, msg):
        self.paused = msg.data.split(':')[0] in ('APPROACH', 'SETTLE', 'SWITCH_GAIT', 'CROSS')

    def on_crossed(self, msg):
        self.tracker.mark_crossed(int(msg.data))
        self.get_logger().info(f'obstacle {msg.data} marked as crossed')

    def hint_for(self, entry_xy, stamp):
        """Label from a recent hint whose bearing range contains the entry point."""
        best = None
        for t, h in self.hints:
            if time.monotonic() - t > self.hint_timeout:
                continue
            try:
                tf = self.tf_buffer.lookup_transform(h.header.frame_id, self.global_frame, Time())
            except Exception:
                continue
            p = transform_points(np.array([[entry_xy[0], entry_xy[1], 0.0]]), tf)[0]
            bearing = math.atan2(p[1], p[0])
            if p[0] > 0 and h.bearing_right <= bearing <= h.bearing_left:
                if best is None or h.confidence > best.confidence:
                    best = h
        return best.label if best else None

    def on_cloud(self, topic, msg):
        self.latest[topic] = (time.monotonic(), msg)

    def cloud_in_global(self, msg):
        """(points (N,3) in global_frame, sensor xy, robot xy, robot yaw) for one cloud, all at the
        cloud's own stamp, or None while TF for that stamp is not there yet.

        Never the latest TF instead: a cloud taken while the dog turns, placed with a TF from a
        few hundred ms later, puts the obstacle in the wrong place (a confirmed phantom stairs
        1.2 m off in a Gazebo run while the TF lagged)."""
        stamp = Time.from_msg(msg.header.stamp)
        try:
            tf = self.tf_buffer.lookup_transform(self.global_frame, msg.header.frame_id, stamp,
                                                 timeout=Duration(seconds=0.02))
            rtf = self.tf_buffer.lookup_transform(self.global_frame, self.robot_frame, stamp)
        except Exception as e:
            self.get_logger().debug(f'no TF {msg.header.frame_id} -> {self.global_frame} yet: {e}')
            return None
        n = max(1000, self.max_points // max(1, len(self.cloud_topics)))
        pts = cloud_to_xyz(msg, n)
        if len(pts) == 0:
            return None
        q = rtf.transform.rotation
        return (transform_points(pts, tf),
                np.array([tf.transform.translation.x, tf.transform.translation.y]),
                np.array([rtf.transform.translation.x, rtf.transform.translation.y]),
                quat_to_yaw(q.x, q.y, q.z, q.w))

    def process(self):
        """Detect in each fresh cloud separately, primary (first topic) first.

        The primary cloud (the Gemini) is the only one trusted for the type and the exact entry: it
        sees step edges sharply. Secondary clouds (the Mid-360) find obstacles all round and
        further away, so the search needs fewer spins, but their 1 deg rings measure edges
        coarsely: their candidates only place or move a track (no type vote, the mission drives
        up to look with the camera), and those inside the primary's view are dropped, so they
        never disturb the square-up. Merging both clouds into one cluster was tried first and made
        the entry jump about by 10 cm in the Gazebo runs."""
        now = time.monotonic()
        if self.paused:
            return
        fresh = [(t, m) for t, (rt, m) in self.latest.items() if now - rt < self.cloud_max_age]
        if not fresh:
            return
        received = {t: rt for t, (rt, _m) in self.latest.items()}
        self.latest = {}                 # each cloud is used once
        self.last_proc = now
        fresh.sort(key=lambda tm: self.cloud_topics.index(tm[0]))
        floor = float('nan')
        for topic, msg in fresh:
            primary = topic == self.cloud_topics[0]
            r = self.cloud_in_global(msg)
            if r is None:
                # TF for its stamp not in yet: try again next tick (until cloud_max_age), unless
                # a newer cloud of this topic came in meanwhile
                self.latest.setdefault(topic, (received[topic], msg))
                self.tf_waits += 1
                continue
            pts, sensor_xy, robot_xy, robot_yaw = r
            dx, dy = pts[:, 0] - robot_xy[0], pts[:, 1] - robot_xy[1]
            keep = np.hypot(dx, dy) < (self.max_range if primary else self.secondary_max_range)
            c, s = math.cos(robot_yaw), math.sin(robot_yaw)
            u, v = c * dx + s * dy, -s * dx + c * dy
            bx0, bx1, by0, by1 = self.self_box
            keep &= ~((u > bx0) & (u < bx1) & (v > by0) & (v < by1))
            pts = pts[keep]
            params = self.params
            if not primary and not math.isnan(floor):
                # the Mid-360 hardly sees the floor near the dog: use the camera's floor height
                params = dataclasses.replace(params, fixed_floor_z=floor)
            rejected = []
            fz, cands = detect_obstacles(pts, sensor_xy, params, rejected)
            if primary:
                floor = fz
            self.unexplored.update(rejected, now, 0.0 if primary else 0.30)
            if primary:
                types = [self.config.classify(cd, self.hint_for(cd.entry_xy, None))
                         if np.hypot(*(cd.entry_xy - sensor_xy)) < self.classify_range else None
                         for cd in cands]
            else:
                cands = [cd for cd in cands if not self.in_primary_view(cd.entry_xy, robot_xy, robot_yaw)]
                types = [None] * len(cands)
            self.tracker.update(cands, types, now)
            self.clouds_processed += 1
            for cnd, t in zip(cands, types):
                self.get_logger().debug(
                    f'{topic} {t}: entry ({cnd.entry_xy[0]:.2f},{cnd.entry_xy[1]:.2f}) '
                    f'yaw {math.degrees(cnd.yaw):.0f} step {cnd.entry_step_height:.3f} '
                    f'width {cnd.face_width:.2f} depth {cnd.depth:.2f} maxh {cnd.max_height:.2f}')

    def in_primary_view(self, xy, robot_xy, robot_yaw):
        """Is xy where the primary (forward depth camera) sees well?"""
        rng, half = self.primary_view
        dx, dy = xy[0] - robot_xy[0], xy[1] - robot_xy[1]
        if math.hypot(dx, dy) > rng:
            return False
        bearing = math.atan2(dy, dx) - robot_yaw
        return abs(math.atan2(math.sin(bearing), math.cos(bearing))) < math.radians(half)

    def publish(self):
        out = ObstacleArray()
        out.header.frame_id = self.global_frame
        out.header.stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        now_ros = self.get_clock().now()
        for t in self.tracker.tracks:
            o = Obstacle()
            o.id = t.id
            o.type = t.type
            o.entry_pose = make_pose(t.x, t.y, t.yaw)
            o.entry_width = float(t.entry_width)
            o.entry_step_height = float(t.entry_step_height)
            o.face_width = float(t.face_width)
            o.depth = float(t.depth)
            o.max_height = float(t.max_height)
            o.observations = t.observations
            o.confirmed = self.tracker.confirmed(t)
            o.crossed = t.crossed
            age = time.monotonic() - t.last_seen
            o.last_seen = (now_ros - Duration(seconds=age)).to_msg()
            out.obstacles.append(o)
            markers.markers.extend(self._markers(o, out.header))
        self.pub.publish(out)
        self.marker_pub.publish(markers)
        self.publish_unexplored(out)
        if out.obstacles:
            self.get_logger().info(
                'tracks: ' + '; '.join(
                    f'{o.id}:{o.type}{"" if o.confirmed else "?"}{" crossed" if o.crossed else ""} '
                    f'({o.entry_pose.position.x:.2f},{o.entry_pose.position.y:.2f}) '
                    f'step {o.entry_step_height:.2f} w {o.face_width:.2f} d {o.depth:.2f} '
                    f'x{o.observations}' for o in out.obstacles),
                throttle_duration_sec=3.0)
        self.get_logger().info(f'clouds processed {self.clouds_processed}, held a tick for TF '
                               f'{self.tf_waits}', throttle_duration_sec=30.0)

    def publish_unexplored(self, known):
        self.unexplored.prune([(*pose_xyyaw(o.entry_pose), o.depth, o.face_width)
                               for o in known.obstacles])
        out = ObstacleArray()
        out.header = known.header
        for t in self.unexplored.tracks:
            o = Obstacle()
            o.id = t['id']
            o.type = 'unexplored'
            o.entry_pose = make_pose(float(t['center'][0]), float(t['center'][1]), t['yaw'])
            o.depth = float(2 * t['half'][0])
            o.face_width = float(2 * t['half'][1])
            o.max_height = float(t['max_height'])
            o.observations = t['observations']
            o.confirmed = self.unexplored.confirmed(t)
            out.obstacles.append(o)
        self.unexplored_pub.publish(out)

    def _markers(self, o, header):
        arrow = Marker()
        arrow.header = header
        arrow.ns, arrow.id, arrow.type = 'entry', o.id, Marker.ARROW
        arrow.pose = o.entry_pose
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.5, 0.06, 0.06
        arrow.color.a = 1.0
        if o.crossed:
            arrow.color.b = 1.0
        elif o.confirmed:
            arrow.color.g = 1.0
        else:
            arrow.color.r, arrow.color.g = 1.0, 0.6
        text = Marker()
        text.header = header
        text.ns, text.id, text.type = 'label', o.id, Marker.TEXT_VIEW_FACING
        text.pose = make_pose(o.entry_pose.position.x, o.entry_pose.position.y, 0.0, 0.5)
        text.scale.z = 0.15
        text.color.r = text.color.g = text.color.b = text.color.a = 1.0
        text.text = f'{o.id}:{o.type} step {o.entry_step_height*100:.0f}cm x{o.observations}'
        return [arrow, text]


def main():
    rclpy.init()
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
