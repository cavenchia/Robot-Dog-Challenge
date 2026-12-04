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
  /lite3_nav/depth_snapshot (Float32)     depth snapshot mode (snapshot_topic set): listen to the
                                          depth cloud for this many seconds (the mission sends it
                                          at each cell stop). See on_snapshot().
Publishes
  /obstacles (ObstacleArray)              tracked obstacles in global_frame, 2 Hz
  /obstacles/markers (MarkerArray)        for RViz
  /obstacles/unexplored (ObstacleArray)   raised clusters with no entry seen yet (type
                                          "unexplored", entry_pose = cluster centre, depth/face_width
                                          = its size): mission_runner looks at them from other sides
"""

import copy
import os
import dataclasses
import json
import collections
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.duration import Duration
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32, String, UInt32
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros

from lite3_obstacle_msgs.msg import Obstacle, ObstacleArray, ObstacleHint

from . import geometry
from .geometry import DetectorParams, detect_obstacles, estimate_floor_near, quat_to_yaw
from .obstacle_types import BOX_TILES, Tracker, load_config
from .ros_utils import cloud_to_xyz, make_pose, pose_xyyaw, transform_points
from .unexplored import UnexploredTracker
from .rooms import RoomParams, find_rooms
from .tall_sheet import find_tall_sheets
from .stairs_top import OpenFrames, StairsTopMap, open_fraction
from .step_edges import EdgeMap
from .geometry import Candidate, Rect

# opt-in (LITE3_WALL_FOOT_REJECT=true): the outer wall's foot is not a tile. Off by default:
# real tiles in outline cells seen side-on may put a raw entry near the wall (untested on the dog)
WALL_FOOT_REJECT = os.environ.get('LITE3_WALL_FOOT_REJECT', 'false').lower() in ('1', 'true', 'on', 'yes')
# the stairs by their top tread, and handrails (open frames) never curtains (stairs_top.py;
# Iyaad 26 Nov, bag full1). On by default; LITE3_STAIRS_TOP=false turns it off
STAIRS_TOP = os.environ.get('LITE3_STAIRS_TOP', 'true').lower() in ('1', 'true', 'on', 'yes')
STAIRS_TOP_MAX_TILT = 6.0       # deg: tread heights only from a dog standing level
STAIRS_TOP_FLOOR_TOL = 0.05     # m: ...on the hall floor (a box top as "floor" made false tops)



def drop_under_robot(pts, robot, box):
    """Points (N, 3+) outside box = (xmin, xmax, ymin, ymax) in the frame of robot (x, y, yaw)."""
    x, y, yaw = robot
    c, sn = math.cos(yaw), math.sin(yaw)
    dx, dy = pts[:, 0] - x, pts[:, 1] - y
    u, v = c * dx + sn * dy, -sn * dx + c * dy
    inside = (u >= box[0]) & (u <= box[1]) & (v >= box[2]) & (v <= box[3])
    return pts[~inside]

class ObstacleDetector(Node):

    def __init__(self):
        super().__init__('obstacle_detector')
        d = DetectorParams()
        self.declare_parameter('cloud_topic', '/camera/depth/points')
        # several clouds: e.g. ['/camera/depth/points', '/livox/points']. Empty = [cloud_topic].
        self.declare_parameter('cloud_topics', [''])
        self.declare_parameter('cloud_max_age', 0.5)      # s; older clouds are skipped
        # depth snapshot mode (caven 2026-11-22, opt-in): the depth cloud only while the dog
        # stands still at a cell stop. '' = off. When set, this topic is subscribed only for the
        # seconds asked on snapshot_trigger, at most snapshot_max_clouds clouds are used, and
        # each is a primary cloud (types and entries), its type votes worth snapshot_vote_weight
        # (a 2 s stop gives 2-3 depth clouds against ~10 LiDAR clouds a second while walking)
        self.declare_parameter('snapshot_topic', '')
        self.declare_parameter('snapshot_trigger', '/lite3_nav/depth_snapshot')
        # the curtain as the one thin sheet taller than the walls (caven 2026-11-22: between
        # two box tiles the hanging-panel test can miss it). On by default since the 22 Nov
        # A/B (found 4/4 at 6-35 s vs 3/4 at 63-122 s; caven 22 Nov "yes");
        # LITE3_TALL_CURTAIN=false turns it off
        self.declare_parameter('tall_curtain', os.environ.get('LITE3_TALL_CURTAIN', 'true').lower()
                               in ('1', 'true', 'on'))
        self.declare_parameter('snapshot_max_clouds', 3)
        self.declare_parameter('snapshot_vote_weight', 3)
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
        # confirmed obstacles as points on /obstacles/footprints, for Nav2's known_layer: the
        # LiDAR clears low things (the 10-15 cm stairs, a terrain cell) behind the dog by
        # raytracing, and Nav2 would then plan or back up over them. Spacing in metres.
        # half the costmap cell: at exactly one cell, float rounding puts two points in one cell
        # and none in the next, leaving holes in the known obstacle
        self.declare_parameter('footprint_spacing', 0.025)
        self.declare_parameter('footprint_padding', 0.08)   # added on every side (m)
        # types Nav2 may walk over (terrain_gate.py takes their bumps out of the costmap clouds):
        # no footprint for them, crossed or not, or known_layer would wall them off again
        # (match terrain_gate's passable_types; [''] puts every type back in)
        self.declare_parameter('footprint_skip_types', ['terrain_cell', 'terrain_blocks',
                                                        'terrain_triangles', 'course_step'])
        # the same points in the local costmap's frame on /obstacles/footprints_local, moved with
        # the latest map->odom. Nav2's local known_layer reads this one, so it doesn't need
        # map->odom at the cloud's own stamp.
        self.declare_parameter('footprint_local_frame', 'odom')
        # leave out the points under the dog itself (a box in robot_frame: xmin xmax ymin ymax).
        # A crossing ends with the dog's back legs just past the far edge, inside the padded
        # region; with those cells lethal Nav2 could not plan or move from there at all. Nav2's
        # known_layer clears under the footprint, and the cells the dog walks off are marked
        # again by the next cloud, so it still can't step back onto the obstacle.
        self.declare_parameter('footprint_robot_clear', [-0.43, 0.43, -0.30, 0.30])
        for name in ('cell', 'min_raise', 'max_consider_height', 'face_band', 'flush_band', 'profile_bin',
                     'edge_percentile', 'min_entry_width', 'max_entry_step', 'min_face_support',
                     'max_rough_entry_step', 'rough_entry_min',
                     'min_cluster_extent', 'fixed_floor_z', 'tall_height', 'hang_min_height',
                     'attach_margin', 'hang_floor_behind', 'hang_occluder_dist',
                     'curtain_min_width', 'curtain_max_thickness',
                     'curtain_min_panel_height', 'curtain_view_top_margin',
                     'curtain_end_gap', 'floor_near_max', 'floor_near_halfwidth',
                     'floor_near_band', 'floor_near_fraction', 'split_cell',
                     'split_min_length', 'low_join'):
            self.declare_parameter(name, float(getattr(d, name)))
        self.declare_parameter('min_cluster_cells', d.min_cluster_cells)
        self.declare_parameter('min_bin_points', d.min_bin_points)
        self.declare_parameter('floor_near_min_points', d.floor_near_min_points)
        self.declare_parameter('drop_seen_through', bool(d.drop_seen_through))
        self.declare_parameter('prefer_face_on', bool(d.prefer_face_on))
        self.stand_height = None        # base above the floor, learnt on flat floor

        gp = self.get_parameter
        self.params = DetectorParams(**{
            name: gp(name).value for name in DetectorParams.__dataclass_fields__
            if name not in ('floor_bin', 'floor_min_fraction')})
        # said once at start-up, so a run's log shows which opt-ins reached the node
        self.get_logger().info(
            f'detector: split_cell {self.params.split_cell:.2f} '
            f'(LITE3_SPLIT_CLUSTERS={os.environ.get("LITE3_SPLIT_CLUSTERS", "")!r}), '
            f'drop_seen_through {self.params.drop_seen_through}, '
            f'prefer_face_on {self.params.prefer_face_on}')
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
        self.tracker.rail_height = self.config.stairs_rail_height
        self.unexplored = UnexploredTracker()
        self.hints = []
        self.last_proc = 0.0
        self.clouds_processed = 0
        self.tf_waits = 0                # clouds held back a tick for their TF
        topics = [t for t in gp('cloud_topics').value if t] or [gp('cloud_topic').value]
        self.cloud_topics = list(dict.fromkeys(topics))
        self.snapshot_topic = gp('snapshot_topic').value.strip()
        if self.snapshot_topic in self.cloud_topics and len(self.cloud_topics) > 1:
            self.cloud_topics.remove(self.snapshot_topic)     # snapshot only, not all the time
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
        self.snap_max = max(1, int(gp('snapshot_max_clouds').value))
        self.snap_weight = max(1, int(gp('snapshot_vote_weight').value))
        self.snap_sub = None
        self.snap_until = 0.0
        self.snap_used = 0
        self.snap_count = 0
        self.snap_typed = []
        # the relay's copy (on the VC, published only during a snapshot) is subscribed for good
        # from the start: subscribing at the trigger lost the first snapshot to discovery
        # (D tr98: snapshot 1 "0 clouds, nothing typed" in every run)
        self.snap_keep = self.snapshot_topic.startswith('/lite3_nav/relay/') or \
            os.environ.get('LITE3_SNAPSHOT_KEEP_SUB', '').lower() in ('1', 'true', 'yes')
        if self.snapshot_topic and self.snap_keep:
            self.snap_sub = self.create_subscription(
                PointCloud2, self.snapshot_topic, self.on_snapshot_cloud, qos_profile_sensor_data)
        self.tall_curtain = bool(gp('tall_curtain').value)
        self.ground_z = None            # the hall floor: the lowest floor seen (not a box top)
        self.floor_fits = collections.deque(maxlen=1000)   # ~3 min: box tops never most of it
        self.sheets_logged = []
        if self.snapshot_topic:
            self.create_subscription(Float32, gp('snapshot_trigger').value, self.on_snapshot, 10)
            self.create_timer(0.2, self.end_snapshot)
        self.create_subscription(ObstacleHint, '/obstacle_hints', self.on_hint, 10)
        self.create_subscription(UInt32, '/obstacle_crossed', self.on_crossed, 10)
        # opt-in (LITE3_GRID_SNAP=true): low raised clusters re-fitted to their course grid
        # cell (geometry.grid_snap_candidate). The grid from /mission/grid, or the grid_json
        # parameter for bag replays without the mission
        self.declare_parameter('grid_json', '')
        self.grid_snap = os.environ.get('LITE3_GRID_SNAP', '').lower() in ('1', 'true', 'on', 'yes')
        self.course_grid = None
        if gp('grid_json').value:
            self.on_grid(String(data=gp('grid_json').value))
        from .override import latched_qos
        self.create_subscription(String, '/mission/grid', self.on_grid, latched_qos())
        if self.grid_snap:
            self.get_logger().info('detector: grid snap on (LITE3_GRID_SNAP)')
        # don't update tracks while the dog is on or right at an obstacle (tilted, too close)
        self.paused = False
        self.create_subscription(String, '/crossing_manager/state', self.on_manager_state, 10)
        self.pub = self.create_publisher(ObstacleArray, '/obstacles', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/obstacles/markers', 10)
        self.unexplored_pub = self.create_publisher(ObstacleArray, '/obstacles/unexplored', 10)
        self.footprint_pub = self.create_publisher(PointCloud2, '/obstacles/footprints', 10)
        self.footprint_local_pub = self.create_publisher(PointCloud2, '/obstacles/footprints_local',
                                                         10)
        self.footprint_local_frame = gp('footprint_local_frame').value
        self.footprint_spacing = max(0.02, float(gp('footprint_spacing').value))
        self.footprint_padding = max(0.0, float(gp('footprint_padding').value))
        self.footprint_robot_clear = [float(v) for v in gp('footprint_robot_clear').value]
        self.create_timer(0.5, self.publish)
        # rooms beside the path from the LiDAR alone (rooms.py, PR #29): a top view of what
        # stands 0.35-1.7 m above the floor, accumulated over the run, searched every 2 s for
        # compact low clutter (props) near the path. JSON list on /lite3_nav/rooms
        self.room_p = RoomParams()
        self.room_grid = None            # (counts, tall, x0, y0)
        self.room_path = []
        self.room_pub = self.create_publisher(String, '/lite3_nav/rooms', 10)
        self.create_timer(2.0, self.publish_rooms)
        # measured step edges (box tiles) and the floor seen round the dog, remembered over
        # the run, for the mission's back-off / side-step guard (step_edges.py, caven
        # 2026-11-22: never back off or side-step near a box edge, by measurement not label)
        self.edges = None
        self.edge_robot = None
        self.edge_pub = self.create_publisher(OccupancyGrid, '/lite3_nav/step_edges', 10)
        self.create_timer(0.5, self.publish_edges)
        # the stairs by their top tread and open frames (stairs_top.py, LITE3_STAIRS_TOP)
        self.top_map = None
        self.open_frames = OpenFrames()
        self.tops_logged = []
        self.frames_logged = []
        if STAIRS_TOP:
            self.create_timer(1.0, self.update_stairs_tops)
            self.get_logger().info('detector: stairs by their top tread on (LITE3_STAIRS_TOP)')
        self.get_logger().info(
            f'listening on {self.cloud_topics}'
            f'{f" (+ {self.snapshot_topic} at cell stops)" if self.snapshot_topic else ""}, '
            f'tracking in {self.global_frame}, '
            f'types: {[t.name for t in self.config.types]}')

    def on_hint(self, msg):
        self.hints.append((time.monotonic(), msg))
        self.hints = [(t, h) for t, h in self.hints if time.monotonic() - t < self.hint_timeout]

    def on_manager_state(self, msg):
        self.paused = msg.data.split(':')[0] in ('APPROACH', 'SETTLE', 'SWITCH_GAIT', 'CROSS')

    def on_crossed(self, msg):
        def extent(name, depth):
            t = self.config.type_by_name(name)
            return t.extent(depth) if t is not None else depth
        self.tracker.mark_crossed(int(msg.data), extent)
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

    def on_snapshot(self, msg):
        """Depth snapshot: subscribe to the depth cloud for msg.data seconds (one cell stop).
        On the dog the relay pulls the depth cloud from the NUC only while it is asked for
        (cloud_relay on_demand), so the link carries it ~2 s per cell, not all the time."""
        secs = max(0.3, min(5.0, float(msg.data)))
        self.snap_until = time.monotonic() + secs
        self.snap_used = 0
        self.snap_count += 1
        self.snap_typed = []
        if self.snap_sub is None:
            self.snap_sub = self.create_subscription(
                PointCloud2, self.snapshot_topic, self.on_snapshot_cloud, qos_profile_sensor_data)

    def on_snapshot_cloud(self, msg):
        if time.monotonic() < self.snap_until and self.snap_used < self.snap_max:
            self.latest[self.snapshot_topic] = (time.monotonic(), msg)

    def end_snapshot(self):
        if self.snap_sub is None or self.snap_until == 0.0 or \
                time.monotonic() < self.snap_until + 0.3:
            return
        if self.snap_keep:
            self.snap_until = 0.0       # (reported once; the subscription stays)
        else:
            self.destroy_subscription(self.snap_sub)
            self.snap_sub = None
        typed = ', '.join(self.snap_typed) or 'nothing typed'
        self.get_logger().info(f'depth snapshot {self.snap_count}: {self.snap_used} clouds, '
                               f'{typed}')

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
        # the body's tilt from level (deg): R[2][2] = cos(tilt)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (q.x * q.x + q.y * q.y)))))
        return (transform_points(pts, tf),
                np.array([tf.transform.translation.x, tf.transform.translation.y]),
                np.array([rtf.transform.translation.x, rtf.transform.translation.y]),
                quat_to_yaw(q.x, q.y, q.z, q.w), rtf.transform.translation.z,
                tf.transform.translation.z, tilt)

    def add_room_points(self, pts, floor_z, robot_xy):
        p = self.room_p
        if self.room_grid is None:
            # a fixed 24 m square round where the dog first was (the course is 4 x 6 m)
            x0, y0 = robot_xy[0] - 12.0, robot_xy[1] - 12.0
            n = int(24.0 / p.res) + 1
            self.room_grid = (np.zeros((n, n), np.int32), np.zeros((n, n), np.int32), x0, y0)
        counts, tall, x0, y0 = self.room_grid
        h = pts[:, 2] - floor_z
        k = (h > p.min_height) & (h <= p.max_height)
        ix = ((pts[k, 0] - x0) / p.res).astype(int)
        iy = ((pts[k, 1] - y0) / p.res).astype(int)
        hi = h[k] > p.tall_height
        ok = (ix >= 0) & (ix < counts.shape[0]) & (iy >= 0) & (iy < counts.shape[1])
        np.add.at(counts, (ix[ok], iy[ok]), 1)
        np.add.at(tall, (ix[ok & hi], iy[ok & hi]), 1)
        if not self.room_path or math.hypot(robot_xy[0] - self.room_path[-1][0],
                                            robot_xy[1] - self.room_path[-1][1]) > 0.1:
            self.room_path.append((float(robot_xy[0]), float(robot_xy[1])))

    def publish_edges(self):
        if self.edges is None or self.edge_robot is None:
            return
        w = self.edges.window(self.edge_robot)
        if w is None:
            return
        x0, y0, nx, ny, data = w
        m = OccupancyGrid()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.global_frame
        m.info.resolution = float(self.edges.res)
        m.info.width, m.info.height = int(nx), int(ny)
        m.info.origin.position.x, m.info.origin.position.y = float(x0), float(y0)
        m.info.origin.orientation.w = 1.0
        m.data = data.tolist()
        self.edge_pub.publish(m)

    def publish_rooms(self):
        if self.room_grid is None or not self.room_path:
            return
        try:
            counts, tall, x0, y0 = self.room_grid
            rooms = find_rooms(counts, tall, x0, y0, np.array(self.room_path), self.room_p)
        except Exception as e:          # noqa: BLE001
            self.get_logger().error(f'room finder failed: {e!r}', throttle_duration_sec=10.0)
            return
        out = [dict(x=round(r.x, 2), y=round(r.y, 2), sx=round(r.size_x, 2),
                    sy=round(r.size_y, 2), area=round(r.area, 2), tall=round(r.tall_frac, 3))
               for r in rooms]
        known = getattr(self, 'rooms_logged', [])
        for r in out:
            if not any(math.hypot(r['x'] - a, r['y'] - b) < 0.5 for a, b in known):
                known.append((r['x'], r['y']))
                self.get_logger().info(f"room (LiDAR) at ({r['x']:.2f},{r['y']:.2f}), "
                                       f"{r['sx']:.1f} x {r['sy']:.1f} m")
        self.rooms_logged = known
        self.room_pub.publish(String(data=json.dumps(out)))

    def process(self):
        try:
            self._process()
        except Exception as e:          # noqa: BLE001
            # one bad cloud (an odd real-sensor frame) must not end the node: rclpy re-raises a
            # timer's exception out of spin(), and the dog would walk on blind
            self.get_logger().error(f'cloud processing failed: {e!r}',
                                    throttle_duration_sec=2.0)

    def _process(self):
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
            # paused while crossing, but the floor under the feet is still floor the dog stood
            # on (C15 "walked floor counts as seen"): sp1 E s_718, up on the tile it had just
            # crossed onto, the one slow back-off refused for "48% of the floor behind never
            # seen", the floor it walked over during the crossing, ~50 s pinned
            if self.edges is not None:
                try:
                    rtf = self.tf_buffer.lookup_transform(self.global_frame, self.robot_frame,
                                                          Time())
                    q = rtf.transform.rotation
                    self.edges.mark_walked((rtf.transform.translation.x,
                                            rtf.transform.translation.y,
                                            quat_to_yaw(q.x, q.y, q.z, q.w)))
                except Exception:       # noqa: BLE001
                    pass
            return
        fresh = [(t, m) for t, (rt, m) in self.latest.items() if now - rt < self.cloud_max_age]
        if not fresh:
            return
        received = {t: rt for t, (rt, _m) in self.latest.items()}
        self.latest = {}                 # each cloud is used once
        self.last_proc = now
        # a depth snapshot first, then the primary, then the rest
        fresh.sort(key=lambda tm: -1 if tm[0] == self.snapshot_topic
                   else self.cloud_topics.index(tm[0]))
        floor = float('nan')
        for topic, msg in fresh:
            snap = topic == self.snapshot_topic
            primary = snap or topic == self.cloud_topics[0]
            r = self.cloud_in_global(msg)
            if r is None:
                # TF for its stamp not in yet: try again next tick (until cloud_max_age), unless
                # a newer cloud of this topic came in meanwhile
                self.latest.setdefault(topic, (received[topic], msg))
                self.tf_waits += 1
                continue
            pts, sensor_xy, robot_xy, robot_yaw, robot_z, sensor_z, tilt = r
            dx, dy = pts[:, 0] - robot_xy[0], pts[:, 1] - robot_xy[1]
            keep = np.hypot(dx, dy) < (self.max_range if primary else self.secondary_max_range)
            c, s = math.cos(robot_yaw), math.sin(robot_yaw)
            u, v = c * dx + s * dy, -s * dx + c * dy
            bx0, bx1, by0, by1 = self.self_box
            keep &= ~((u > bx0) & (u < bx1) & (v > by0) & (v < by1))
            pts = pts[keep]
            if not snap and 'depth' not in topic and self.stand_height is not None:
                self.add_room_points(pts, robot_z - self.stand_height, robot_xy)
            if STAIRS_TOP and not snap and 'depth' not in topic and 'camera' not in topic and \
                    self.stand_height is not None and self.ground_z is not None and \
                    tilt < STAIRS_TOP_MAX_TILT and \
                    abs(robot_z - self.stand_height - self.ground_z) < STAIRS_TOP_FLOOR_TOL:
                # tread heights only from a dog standing level on the hall floor
                if self.top_map is None:
                    self.top_map = StairsTopMap(robot_xy[0] - 12.0, robot_xy[1] - 12.0)
                self.top_map.add(pts, robot_z - self.stand_height, robot_xy)
            if not snap:
                if self.edges is None:
                    self.edges = EdgeMap(robot_xy[0] - 12.0, robot_xy[1] - 12.0)
                self.edges.update(pts, robot_xy)
                self.edges.mark_walked((robot_xy[0], robot_xy[1], robot_yaw))
                self.edge_robot = robot_xy
            params = self.params
            if primary and math.isnan(params.fixed_floor_z):
                # the floor the dog stands on, not the lowest one in view (the lab floor past the
                # edge of the raised course base)
                uk, vk = u[keep], v[keep]
                fz_near = estimate_floor_near(uk, vk, pts[:, 2], params)
                # the lowest surface in front within 1.5 m: on a 1 m platform cell the band
                # nearest the feet can be the next cell already (challenge course 2026-11-10:
                # the "floor" was a ledge 10 cm up on the cell ahead and nothing looked raised)
                near = (uk > 0.0) & (uk < 1.5) & (np.abs(vk) < params.floor_near_halfwidth)
                low = float(np.percentile(pts[near, 2], 5)) \
                    if np.count_nonzero(near) >= params.floor_near_min_points else float('nan')
                # a floor at the body's own height is a wall's foot, not the floor: in a dead end
                # the Mid-360 sees only the walls from z 0.24 up (bag t1 e83c, 2026-11-23), and a
                # fit there made stand_height ~0 and the walls into low steps
                def stand_ok(f):
                    return math.isnan(f) or 0.18 <= robot_z - f <= 0.55
                if not (stand_ok(fz_near) and stand_ok(low)):
                    now = time.monotonic()
                    if now - getattr(self, 'floor_bad_logged', 0.0) > 5.0:
                        self.floor_bad_logged = now
                        bad = fz_near if not stand_ok(fz_near) else low
                        self.get_logger().info(
                            f'floor fit {bad:.2f} at the body\'s height (base {robot_z:.2f}): '
                            f'a wall\'s foot, not the floor; keeping the stand height')
                    if not stand_ok(fz_near):
                        fz_near = float('nan')
                    if not stand_ok(low):
                        low = float('nan')
                if not math.isnan(fz_near) and not math.isnan(low) and fz_near - low < 0.03:
                    # one flat floor ahead: the one under the feet. Remember how high the body
                    # stands above it, for views that show no floor near the feet
                    self.stand_height = robot_z - fz_near
                elif self.stand_height is not None:
                    fz_near = robot_z - self.stand_height
                elif not math.isnan(low):
                    fz_near = low if math.isnan(fz_near) else min(fz_near, low)
                if not math.isnan(fz_near):
                    params = dataclasses.replace(params, fixed_floor_z=fz_near)
            if not primary and not math.isnan(floor):
                # the Mid-360 hardly sees the floor near the dog: use the camera's floor height
                params = dataclasses.replace(params, fixed_floor_z=floor)
            rejected = []
            fz, cands = detect_obstacles(pts, sensor_xy, params, rejected, sensor_z=sensor_z)
            if geometry.SPLITS[0] != getattr(self, 'splits_logged', 0):
                self.splits_logged = geometry.SPLITS[0]
                self.get_logger().info(f'split long low clusters: {geometry.SPLITS[0]} extra '
                                       'parts so far', throttle_duration_sec=10.0)
            if primary:
                floor = fz
            if not math.isnan(fz):
                # a low percentile of the recent floor fits, not the lowest ever: one fit 0.29 m
                # low (the troughs) put every 0.55 m wall top at 0.84 "above the hall floor" and
                # 12 false tall-sheet curtains on the tiles (3x5_real tr24 D t1 on c4f0e7c)
                self.floor_fits.append(fz)
                if len(self.floor_fits) >= 5:
                    self.ground_z = float(np.percentile(self.floor_fits, 10))
            if self.tall_curtain and not snap and 'depth' not in topic and \
                    'camera' not in topic and self.ground_z is not None:
                self.add_tall_sheets(pts, robot_xy, now,
                                     np.array([sensor_xy[0], sensor_xy[1], sensor_z]))
            self.unexplored.update(rejected, now, 0.0 if primary else 0.30)
            if primary:
                dists = [float(np.hypot(*(cd.entry_xy - sensor_xy))) for cd in cands]
                types = [self.config.classify(cd, self.hint_for(cd.entry_xy, None), dist)
                         if dist < self.classify_range else None
                         for cd, dist in zip(cands, dists)]
            else:
                # A hanging panel from the LiDAR is classified and kept even in front of the
                # camera: from under a metre the camera (20 deg down) sees only below the cloth,
                # so in-view LiDAR curtains were dropped and the rest stayed untyped, and the dog
                # stood 0.5 m from a curtain it never knew was there (3x6 round 14, 3 seeds)
                hang = [cd.clearance >= self.params.hang_min_height for cd in cands]
                keep = [h or not self.in_primary_view(cd.entry_xy, robot_xy, robot_yaw)
                        for cd, h in zip(cands, hang)]
                cands = [cd for cd, k in zip(cands, keep) if k]
                hang = [h for h, k in zip(hang, keep) if k]
                types = [self.config.classify(cd, self.hint_for(cd.entry_xy, None),
                                              float(np.hypot(*(cd.entry_xy - sensor_xy))))
                         if h else None for cd, h in zip(cands, hang)]
            if WALL_FOOT_REJECT and self.course_grid is not None and cands:
                # a low candidate whose entry sits within 0.30 m of the course outline is the
                # outer wall's foot, not a tile: a tile's entry is on a cell edge's middle, 0.5
                # m+ from any outer wall. Sim trial 2: the east wall foot (x 3.06) tracked as a
                # 0.22 m triangles tile in 6 runs, blocking the stairs pre-stage poses in (4, 0)
                keep_ = [not self.outline_foot(cd) for cd in cands]
                cands = [cd for cd, k in zip(cands, keep_) if k]
                types = [t for t, k in zip(types, keep_) if k]
            if self.grid_snap and self.course_grid is not None and primary:
                cands = [geometry.grid_snap_candidate(cd, self.course_grid, robot_xy)
                         for cd in cands]
            if snap:
                self.snap_used += 1
                self.snap_typed += [f'{t} ({cd.entry_xy[0]:.1f},{cd.entry_xy[1]:.1f})'
                                    for cd, t in zip(cands, types) if t]
            self.tracker.update(cands, types, now, weight=self.snap_weight if snap else 1,
                                snap=snap)
            self.clouds_processed += 1
            for cnd, t in zip(cands, types):
                self.get_logger().debug(
                    f'{topic} {t}: entry ({cnd.entry_xy[0]:.2f},{cnd.entry_xy[1]:.2f}) '
                    f'yaw {math.degrees(cnd.yaw):.0f} step {cnd.entry_step_height:.3f} '
                    f'width {cnd.face_width:.2f} depth {cnd.depth:.2f} maxh {cnd.max_height:.2f}')

    def outline_foot(self, cd):
        """Low (under 0.25 m, standing) candidate with its entry within 0.30 m of the course
        outline (inside or out)."""
        if cd.clearance > 0.0 or cd.max_height >= 0.25:
            return False
        (gx, gy, gyaw), (xmin, xmax, ymin, ymax), _ = self.course_grid
        c, s = math.cos(gyaw), math.sin(gyaw)
        dx, dy = float(cd.entry_xy[0]) - gx, float(cd.entry_xy[1]) - gy
        u, v = c * dx + s * dy, -s * dx + c * dy
        if not (xmin - 0.3 <= u <= xmax + 0.3 and ymin - 0.3 <= v <= ymax + 0.3):
            return False
        return min(abs(u - xmin), abs(u - xmax), abs(v - ymin), abs(v - ymax)) < 0.30

    def on_grid(self, msg):
        try:
            g = json.loads(msg.data)
            self.course_grid = (tuple(float(v) for v in g['start']),
                                tuple(float(v) for v in g['bounds']), float(g['cell']))
        except (ValueError, KeyError, TypeError):
            pass

    def add_tall_sheets(self, pts, robot_xy, now, sensor=None):
        """Curtain candidates from thin sheets standing above the walls (tall_sheet.py).
        sensor: the LiDAR's (x, y, z) in the map frame, for the open-frame test (STAIRS_TOP)."""
        cands = []
        # the stairs' handrails are thin lines ~0.9 m up too: a sheet on a track with stairs
        # votes is a rail, not the curtain. D real_717r7: stairs track 26, h 0.91, typed curtain
        # and never crossed
        stairs_t = [t for t in self.tracker.tracks
                    if t.type == 'stairs' or t.type_votes.get('stairs', 0) >= 5]

        def on_stairs(xy):
            # on the stairs' own footprint (rails at its sides), not a cell edge beside it
            for t in stairs_t:
                c_, s_ = math.cos(t.yaw), math.sin(t.yaw)
                dx, dy = xy[0] - t.x, xy[1] - t.y
                along, lat = c_ * dx + s_ * dy, -s_ * dx + c_ * dy
                if -0.1 <= along <= max(t.depth, 0.6) + 0.1 and \
                        abs(lat) <= max(t.face_width, 0.8) / 2 + 0.15:
                    return True
            return False
        def on_top_rails(sh):
            # on a firm stairs top's handrail line: parallel to its axis at a long end
            for top in self.tracker.stairs_tops:
                ax = np.asarray(top.axis, float)
                lng = np.array([-ax[1], ax[0]])
                rel = np.asarray(sh.centre, float) - np.asarray(top.centre, float)
                if abs(float(sh.along @ ax)) >= math.cos(math.radians(35.0)) and \
                        abs(abs(float(rel @ lng)) - top.length / 2) <= 0.3 and \
                        abs(float(rel @ ax)) <= top.width / 2 + 0.9:
                    return True
            return False
        for sh in find_tall_sheets(pts, self.ground_z, robot_xy):
            if on_stairs(sh.centre):
                continue
            if STAIRS_TOP:
                if on_top_rails(sh):
                    continue
                if sensor is not None:
                    # rays pass through a handrail frame, the cloth stops them (full1: median
                    # 50-100 % of rays pass on the rails, 0-7 % on the curtain)
                    hits, passes = open_fraction(pts, sensor, sh.centre, sh.along, sh.length,
                                                 self.ground_z)
                    self.open_frames.add(sh.centre, hits, passes)
                if self.open_frames.is_open(sh.centre):
                    if not any(math.hypot(sh.centre[0] - a, sh.centre[1] - b) < 0.5
                               for a, b in self.frames_logged):
                        self.frames_logged.append((float(sh.centre[0]), float(sh.centre[1])))
                        self.get_logger().info(
                            f'tall sheet at ({sh.centre[0]:.2f},{sh.centre[1]:.2f}) is an open '
                            'frame (LiDAR passes through it): a handrail, not a curtain')
                    continue
            nrm = np.array([-sh.along[1], sh.along[0]])
            if float(nrm @ (sh.centre - np.asarray(robot_xy))) < 0:
                nrm = -nrm                  # into the curtain, away from the dog
            cands.append(Candidate(
                entry_xy=np.asarray(sh.centre, float), direction=nrm, entry_width=sh.length,
                entry_step_height=0.0, face_width=sh.length, depth=0.05, max_height=sh.top,
                footprint=Rect(center=np.asarray(sh.centre, float),
                               axes=np.array([nrm, sh.along]),
                               half=np.array([0.025, sh.length / 2])),
                num_points=sh.num_points, clearance=0.3))
            if not any(math.hypot(sh.centre[0] - a, sh.centre[1] - b) < 0.5
                       for a, b in self.sheets_logged):
                self.sheets_logged.append((float(sh.centre[0]), float(sh.centre[1])))
                self.get_logger().info(f'tall sheet (curtain) at ({sh.centre[0]:.2f},'
                                       f'{sh.centre[1]:.2f}), {sh.length:.2f} m, top '
                                       f'{sh.top:.2f} m above the hall floor')
        if cands:
            self.tracker.update(cands, ['curtain'] * len(cands), now)

    def update_stairs_tops(self):
        """1 Hz: the firm stairs tops and open frames, handed to the tracker (stairs_top.py)."""
        try:
            tops = self.top_map.tops() if self.top_map is not None else []
            firm = [t for t in tops if t.firm]
            self.tracker.stairs_tops = firm
            self.tracker.open_frames = self.open_frames.open_places()
            for t in firm:
                if not any(math.hypot(t.centre[0] - a, t.centre[1] - b) < 0.5
                           for a, b in self.tops_logged):
                    self.tops_logged.append((float(t.centre[0]), float(t.centre[1])))
                    self.get_logger().info(
                        f'stairs top tread at ({t.centre[0]:.2f},{t.centre[1]:.2f}), '
                        f'{t.length:.2f} x {t.width:.2f} m, stairs axis '
                        f'{math.degrees(t.axis_yaw):.0f} deg, lower treads {t.low_cells} cells, '
                        f'handrails on {t.rail_sides} sides')
            for msg in self.tracker.top_events:
                self.get_logger().info(msg)
            self.tracker.top_events = []
        except Exception as e:          # noqa: BLE001
            self.get_logger().error(f'stairs top finder failed: {e!r}', throttle_duration_sec=10.0)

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
            nv = sum(t.type_votes.values()) if t.type_votes else 0
            o.type_share = float(t.type_votes.get(t.type, 0)) / nv if nv else 0.0
            o.confirmed = self.tracker.confirmed(t)
            o.crossed = t.crossed
            age = time.monotonic() - t.last_seen
            o.last_seen = (now_ros - Duration(seconds=age)).to_msg()
            out.obstacles.append(o)
            markers.markers.extend(self._markers(o, out.header))
        self.pub.publish(out)
        self.marker_pub.publish(markers)
        self.publish_unexplored(out)
        self.publish_footprints(out)
        extra = {t.id: (t.inner_height, t.clearance, t.type_votes) for t in self.tracker.tracks}
        if out.obstacles:
            self.get_logger().info(
                'tracks: ' + '; '.join(
                    f'{o.id}:{o.type}{"" if o.confirmed else "?"}{" crossed" if o.crossed else ""} '
                    f'({o.entry_pose.position.x:.2f},{o.entry_pose.position.y:.2f}) '
                    f'step {o.entry_step_height:.2f} w {o.face_width:.2f} d {o.depth:.2f} '
                    f'h {o.max_height:.2f} in {extra[o.id][0]:.2f} cl {extra[o.id][1]:.2f} yaw '
                    f'{math.degrees(pose_xyyaw(o.entry_pose)[2]):.0f} '
                    f'x{o.observations} {extra[o.id][2]}' for o in out.obstacles),
                throttle_duration_sec=3.0)
        self.get_logger().info(f'clouds processed {self.clouds_processed}, held a tick for TF '
                               f'{self.tf_waits}', throttle_duration_sec=30.0)

    def footprint_points(self, obstacles):
        """Points (z = 0.10 in the global frame) filling each confirmed obstacle's outline:
        from the entry face, depth (at least the type's min_depth: the camera often sees only
        the front; at most its max_depth: a course step is a strip along its edge, not the
        course behind it) by face_width. Crossed ones as they were when crossed (the region the dog
        drove over); tracks of their far side seen afterwards are left out."""
        rects = []          # (x, y, yaw, depth, width) from the entry face
        skip = set(self.get_parameter('footprint_skip_types').value) - {''}
        if BOX_TILES and os.environ.get('LITE3_GATE_TILES', 'false').lower() not in \
                ('1', 'true', 'yes', 'on'):
            skip = set()        # box tiles are never Nav2-passable (terrain_gate.py)
        for o in obstacles:
            if not o.confirmed or o.crossed or o.type in skip:
                continue
            t = self.config.type_by_name(o.type)
            x, y, yaw = pose_xyyaw(o.entry_pose)
            rects.append((x, y, yaw, max(t.extent(o.depth) if t is not None else o.depth, 0.1),
                          o.face_width))
        for cx, cy, yaw, hd, hw, tname in self.tracker.crossed_regions:
            if tname in skip:
                continue
            rects.append((cx - hd * math.cos(yaw), cy - hd * math.sin(yaw), yaw, 2 * hd, 2 * hw))
        sp, pad = self.footprint_spacing, self.footprint_padding
        pts = []
        for x, y, yaw, depth, width in rects:
            depth, width = max(depth, sp), max(width, sp)
            c, s = math.cos(yaw), math.sin(yaw)
            uu, vv = np.meshgrid(np.arange(-pad, depth + pad + 1e-6, sp),
                                 np.arange(-width / 2 - pad, width / 2 + pad + 1e-6, sp))
            uu, vv = uu.ravel(), vv.ravel()
            pts.append(np.stack([x + c * uu - s * vv, y + s * uu + c * vv,
                                 np.full(uu.shape, 0.10)], axis=1))
        return np.concatenate(pts) if pts else np.zeros((0, 3))

    def publish_footprints(self, known):
        pts = self.footprint_points(known.obstacles)
        if len(pts) and len(self.footprint_robot_clear) == 4:
            try:
                rtf = self.tf_buffer.lookup_transform(self.global_frame, self.robot_frame, Time())
                q = rtf.transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                pts = drop_under_robot(pts, (rtf.transform.translation.x,
                                             rtf.transform.translation.y, yaw),
                                       self.footprint_robot_clear)
            except Exception:
                pass
        self.footprint_pub.publish(
            point_cloud2.create_cloud_xyz32(known.header, pts.astype(np.float32).tolist()))
        lf = self.footprint_local_frame
        if not lf:
            return
        try:
            tf = self.tf_buffer.lookup_transform(lf, self.global_frame, Time())
        except Exception:
            return
        header = copy.copy(known.header)
        header.frame_id = lf
        local = transform_points(pts, tf) if len(pts) else pts
        self.footprint_local_pub.publish(
            point_cloud2.create_cloud_xyz32(header, local.astype(np.float32).tolist()))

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
