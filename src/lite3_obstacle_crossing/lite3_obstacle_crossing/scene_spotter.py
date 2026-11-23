"""scene_spotter: the live, light half of scene recognition on the real dog.

The mission (mission_runner) decides where to walk from /objectives/seen: a JSON list of what the
camera sees now, {id, type, name, range, bearing_deg, face_deg} (docs/LOCATION_REPORT.md). In the
sim, objective_camera fakes it; on the dog, this node makes it from the head camera. It only has
to SPOT things cheaply while the dog walks. Reading them properly happens at the 3 s scan stop
(scene.py SCENE: QR decode + the course VLM), so nothing heavy runs here.

  QR codes      OpenCV detect + decode (Agnes's reader), qr_hz (5 Hz)
  hazard signs  yellow warning triangles by colour + shape, with the QR pass (a few ms)
  survivors     YOLOv8n people at people_px (320) px, people_hz (2 Hz); a poster is flat
                and on a wall (top under 0.8 m), a real person outside the arena is not
  rooms         optional (room_model: clip): CLIP ViT-B/32 on the whole frame, room_hz (1 Hz)

Range, bearing and the panel's facing come from the depth image (scene_vision.locate). Each
detection is put in the map frame to give it a stable id. Everything optional degrades: no
ultralytics -> no survivors, no transformers/CLIP weights -> no rooms, no depth -> QR range from
its printed size.

CPU: torch_threads (2) caps PyTorch, and the node logs its own CPU use and the time per stage
every 10 s ("CPU ..."), which is the measurement to take on the dog.

  ros2 run lite3_obstacle_crossing scene_spotter
  ros2 run lite3_obstacle_crossing scene_spotter --ros-args -p room_model:=clip -p debug_image:=true
"""

import json
import math
import os
import resource
import threading
import time

import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from . import scene_vision as sv

SCENE_TYPES = ('clothes_shop', 'fitness_centre', 'kitchen', 'market', 'workshop', 'clinic',
               'cleaning_room', 'furniture_shop')   # booklet v6.1
ROOM_PROMPTS = {     # booklet v5 scene types; 'none' = corridor, empty cell, outside the arena
    'kitchen': ['a toy kitchen with a stove, sink and microwave', 'toy pots, pans and utensils'],
    'market': ['a toy shop with shelves of toy food and a shopping cart',
               'toy vegetables and cans on a market stall'],
    'workshop': ['toy hand tools such as a hammer, wrench and screwdriver on a bench'],
    'clinic': ['a medical station with a first aid kit and medicine bottles',
               'a toy doctor kit with a red cross'],
    'cleaning_room': ['cleaning supplies: a mop, bucket, broom and spray bottles'],
    'clothes_shop': ['a toy clothes shop with a rack of hanging clothes and a mannequin',
                     'folded shirts, dresses and shoes on shelves'],
    'fitness_centre': ['a toy gym with dumbbells, a treadmill and exercise mats'],
    'furniture_shop': ['a toy furniture shop with sofas, chairs, tables and beds'],
    'none': ['plywood walls and a wooden floor in an empty corridor',
             'an office with desks and computers', 'a close-up of a wooden wall'],
}


class Timer:
    def __init__(self):
        self.t, self.n = 0.0, 0

    def add(self, dt):
        self.t += dt
        self.n += 1

    def take(self):
        r = (1000.0 * self.t / self.n if self.n else 0.0, self.n)
        self.t, self.n = 0.0, 0
        return r


class SceneSpotter(Node):
    def __init__(self):
        super().__init__('scene_spotter')
        P = self.declare_parameter
        P('image_topic', '/camera/color/image_raw/compressed')   # Image or CompressedImage
        P('camera_info_topic', '/camera/color/camera_info')
        P('depth_topic', '/camera/depth/image_raw')               # '' = no depth
        P('depth_info_topic', '/camera/depth/camera_info')
        P('color_hfov_deg', 86.0)       # Gemini 335, used until camera_info arrives
        P('depth_hfov_deg', 90.0)
        P('base_height', 0.30)          # base_link above the floor, m
        P('map_frame', 'map')
        P('robot_frame', 'base_link')
        P('qr_hz', 5.0)
        P('people_hz', 2.0)
        P('room_hz', 1.0)
        P('people_model', 'yolov8n.pt')    # '' = off; ultralytics downloads it on first use
        P('people_px', 320)
        P('people_conf', 0.45)
        P('room_model', 'off')             # 'clip' = CLIP ViT-B/32 room guess (transformers)
        P('room_min_prob', 0.55)
        P('qr_size_m', 0.12)
        P('max_range', 3.5)
        P('keep_s', 0.8)                   # an item stays "in view" this long after a sighting
        P('torch_threads', 2)
        P('debug_image', False)
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.gp = gp

        try:
            import cv2
            cv2.setNumThreads(1)
            self.cv2 = cv2
        except ImportError:
            raise SystemExit('scene_spotter needs OpenCV (python3-opencv)')
        from lite3_obstacle_crossing.scene_vision import qr_detectors
        self.qr_dets = qr_detectors()

        self.lock = threading.Lock()
        self.frame = None              # (stamp_monotonic, BGR image)
        self.frame_qr = self.frame_people = self.frame_room = None
        self.color = None              # Intrinsics of the colour image as received
        self.dcam = None
        self.depth = None              # (monotonic, metres array)
        self.seen = {}                 # id -> (monotonic, entry dict)
        self.tracker = sv.ItemTracker()
        # not self.timers: rclpy's Node has a read-only 'timers' property (crashed at start)
        self.stage_timers = {k: Timer() for k in ('decode', 'qr', 'people', 'room')}
        self.cpu0 = self._cpu()
        self.wall0 = time.monotonic()
        self.frames_in = 0

        from tf2_ros import Buffer, TransformListener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        cb_in, cb_qr, cb_people, cb_room, cb_pub = (MutuallyExclusiveCallbackGroup()
                                                     for _ in range(5))
        from sensor_msgs.msg import CameraInfo, CompressedImage, Image
        topic = gp('image_topic')
        if topic.endswith('compressed'):
            self.create_subscription(CompressedImage, topic, self.on_compressed,
                                     qos_profile_sensor_data, callback_group=cb_in)
        else:
            self.create_subscription(Image, topic, self.on_raw, qos_profile_sensor_data,
                                     callback_group=cb_in)
        self.create_subscription(CameraInfo, gp('camera_info_topic'), self.on_info,
                                 qos_profile_sensor_data, callback_group=cb_in)
        if gp('depth_topic'):
            self.create_subscription(Image, gp('depth_topic'), self.on_depth,
                                     qos_profile_sensor_data, callback_group=cb_in)
            self.create_subscription(CameraInfo, gp('depth_info_topic'), self.on_dinfo,
                                     qos_profile_sensor_data, callback_group=cb_in)

        self.seen_pub = self.create_publisher(String, '/objectives/seen', 10)
        self.event_pub = self.create_publisher(String, '/scene/events', 10)
        self.debug_pub = None
        if gp('debug_image'):
            self.debug_pub = self.create_publisher(CompressedImage, '/scene/debug_image/compressed', 1)

        self.yolo = None
        if gp('people_model'):
            self.yolo = self._load_yolo(gp('people_model'))
        self.clip = None
        if gp('room_model') == 'clip':
            self.clip = self._load_clip()

        self.create_timer(1.0 / gp('qr_hz'), self.qr_step, callback_group=cb_qr)
        if self.yolo is not None:
            self.create_timer(1.0 / gp('people_hz'), self.people_step, callback_group=cb_people)
        if self.clip is not None:
            self.create_timer(1.0 / gp('room_hz'), self.room_step, callback_group=cb_room)
        self.create_timer(0.25, self.publish_seen, callback_group=cb_pub)
        self.create_timer(10.0, self.report_cpu, callback_group=cb_pub)
        self.get_logger().info(
            f'scene_spotter: {topic} -> /objectives/seen | QR+hazard {gp("qr_hz")} Hz, '
            f'people {"off" if self.yolo is None else str(gp("people_hz")) + " Hz"}, '
            f'rooms {"off" if self.clip is None else str(gp("room_hz")) + " Hz"}, '
            f'depth {gp("depth_topic") or "off"}')

    # ------------------------------------------------------------------ models
    def _torch_threads(self):
        try:
            import torch
            torch.set_num_threads(int(self.gp('torch_threads')))
            torch.set_num_interop_threads(1)
        except Exception:
            pass

    def _load_yolo(self, name):
        try:
            from ultralytics import YOLO
            self._torch_threads()
            m = YOLO(name)
            m(np.zeros((self.gp('people_px'), self.gp('people_px'), 3), np.uint8),
              imgsz=self.gp('people_px'), classes=[0], verbose=False)       # warm up
            return m
        except Exception as e:
            self.get_logger().warn(f'no survivor spotting: YOLO {name} not loaded ({e!r}). '
                                   'pip install ultralytics, or people_model:=""')
            return None

    def _load_clip(self):
        try:
            import torch
            from transformers import CLIPModel, CLIPProcessor
            self._torch_threads()
            model = CLIPModel.from_pretrained('openai/clip-vit-base-patch32').eval()
            proc = CLIPProcessor.from_pretrained('openai/clip-vit-base-patch32')
            names, prompts = [], []
            for k, ps in ROOM_PROMPTS.items():
                for p in ps:
                    names.append(k)
                    prompts.append(f'a photo of {p}')
            with torch.no_grad():
                t = model.get_text_features(**proc(text=prompts, return_tensors='pt',
                                                   padding=True))
            t = t if torch.is_tensor(t) else t.pooler_output
            return dict(model=model, proc=proc, names=names, text=t / t.norm(dim=-1, keepdim=True))
        except Exception as e:
            self.get_logger().warn(f'no room spotting: CLIP not loaded ({e!r})')
            return None

    # ------------------------------------------------------------------ inputs
    def on_compressed(self, msg):
        t0 = time.perf_counter()
        img = self.cv2.imdecode(np.frombuffer(msg.data, np.uint8), self.cv2.IMREAD_COLOR)
        self.stage_timers['decode'].add(time.perf_counter() - t0)
        if img is not None:
            self._new_frame(img)

    def on_raw(self, msg):
        enc = msg.encoding.lower()
        ch = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}.get(enc)
        if ch is None:
            return
        a = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)
        a = a[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
        if enc == 'rgb8':
            a = self.cv2.cvtColor(a, self.cv2.COLOR_RGB2BGR)
        elif enc == 'mono8':
            a = self.cv2.cvtColor(a, self.cv2.COLOR_GRAY2BGR)
        self._new_frame(a)

    def _new_frame(self, img):
        h, w = img.shape[:2]
        with self.lock:
            if self.color is None or (self.color.w, self.color.h) != (w, h):
                self.color = (self.color.scaled(w, h) if self.color is not None else
                              sv.Intrinsics.from_fov(w, h, self.gp('color_hfov_deg')))
            f = (time.monotonic(), img)
            self.frame = self.frame_qr = self.frame_people = self.frame_room = f
            self.frames_in += 1

    def on_info(self, msg):
        k = sv.Intrinsics.from_camera_info(msg)
        if k is not None:
            with self.lock:
                if self.color is None or (self.color.w, self.color.h) == (k.w, k.h):
                    self.color = k

    def on_dinfo(self, msg):
        k = sv.Intrinsics.from_camera_info(msg)
        if k is not None:
            self.dcam = k

    def on_depth(self, msg):
        dt = {'16uc1': np.uint16, 'mono16': np.uint16, '32fc1': np.float32}.get(
            msg.encoding.lower())
        if dt is None:
            return
        a = np.frombuffer(bytes(msg.data), dt).reshape(msg.height, -1)[:, :msg.width]
        if self.dcam is None or (self.dcam.w, self.dcam.h) != (msg.width, msg.height):
            self.dcam = sv.Intrinsics.from_fov(msg.width, msg.height, self.gp('depth_hfov_deg'))
        self.depth = (time.monotonic(), sv.depth_in_meters(a, msg.encoding))

    def _take(self, name):
        with self.lock:
            f = getattr(self, name)
            setattr(self, name, None)
            return f, self.color

    def _depth(self, t):
        d = self.depth
        if d is None or abs(d[0] - t) > 0.5:
            return None
        return d[1]

    def _pose(self):
        from .ros_utils import lookup_xyyaw
        for frame in (self.gp('map_frame'), 'odom'):
            p = lookup_xyyaw(self.tf_buffer, frame, self.gp('robot_frame'))
            if p is not None:
                return p
        return None

    # ------------------------------------------------------------------ detection steps
    def qr_step(self):
        f, color = self._take('frame_qr')
        if f is None:
            return
        t, img = f
        t0 = time.perf_counter()
        depth = self._depth(t)
        hits = []
        for text, pts in sv.decode_qr(img, self.qr_dets):
            box = sv.qr_box(pts)
            loc = self._locate(box, color, depth, self.gp('qr_size_m'))
            if loc is not None:
                hits.append(('qr_code', loc, text, box))
        for (u1, v1, u2, v2, s) in sv.hazard_signs(img):
            loc = self._locate((u1, v1, u2, v2), color, depth, 0.15)
            if loc is not None and loc.get('top', 0) < 1.2:
                hits.append(('hazard', loc, '', (u1, v1, u2, v2)))
        self.stage_timers['qr'].add(time.perf_counter() - t0)
        self._add(hits, img if self.debug_pub else None)

    def people_step(self):
        f, color = self._take('frame_people')
        if f is None:
            return
        t, img = f
        t0 = time.perf_counter()
        depth = self._depth(t)
        hits = []
        res = self.yolo(img, imgsz=self.gp('people_px'), classes=[0],
                        conf=self.gp('people_conf'), verbose=False)[0]
        for b in res.boxes:
            box = tuple(float(v) for v in b.xyxy[0])
            if depth is None:
                continue        # can't tell a poster from a person without depth
            loc = self._locate(box, color, depth, None)
            if loc is None:
                continue
            # a survivor is a printed poster on an arena wall (walls ~0.55-0.65 m high): flat
            # and low. A real person outside the arena is tall and not flat.
            if loc['top'] < 0.85 and loc.get('flat') is not False:
                hits.append(('survivor', loc, '', box))
            else:
                self.event('PERSON', f'ignored (top {loc["top"]:.2f} m, flat {loc.get("flat")})')
        self.stage_timers['people'].add(time.perf_counter() - t0)
        self._add(hits, None)

    def room_step(self):
        f, color = self._take('frame_room')
        if f is None:
            return
        t, img = f
        t0 = time.perf_counter()
        import torch
        from PIL import Image as PILImage
        c = self.clip
        small = self.cv2.resize(img, (224, int(224 * img.shape[0] / img.shape[1])))
        with torch.no_grad():
            e = c['model'].get_image_features(**c['proc'](
                images=PILImage.fromarray(self.cv2.cvtColor(small, self.cv2.COLOR_BGR2RGB)),
                return_tensors='pt'))
        e = e if torch.is_tensor(e) else e.pooler_output
        e = e / e.norm(dim=-1, keepdim=True)
        p = (100 * e @ c['text'].T).softmax(-1)[0]
        score = {}
        for name, v in zip(c['names'], p.tolist()):
            score[name] = score.get(name, 0.0) + v
        best = max(score, key=score.get)
        hits = []
        depth = self._depth(t)
        if best != 'none' and score[best] >= self.gp('room_min_prob') and depth is not None:
            h, w = img.shape[:2]
            box = (0.35 * w, 0.3 * h, 0.65 * w, 0.6 * h)   # the middle of the view
            loc = self._locate(box, color, depth, None)
            if loc is not None and 0.6 < loc['range'] < 3.0:
                hits.append((f'room_{best}', loc, '', box))
        self.stage_timers['room'].add(time.perf_counter() - t0)
        self._add(hits, None)

    def _locate(self, box, color, depth, size_m):
        loc = None
        if depth is not None and self.dcam is not None:
            loc = sv.locate(box, color, depth, self.dcam, base_height=self.gp('base_height'))
        if loc is None and size_m:
            loc = sv.locate_without_depth(box, color, size_m, base_height=self.gp('base_height'))
        if loc is None or loc['range'] > self.gp('max_range'):
            return None
        return loc

    def _add(self, hits, debug_img):
        if not hits:
            return
        pose = self._pose()
        now = time.monotonic()
        for typ, loc, text, box in hits:
            if pose is not None:
                cx = pose[0] + sv.REPORT_X * math.cos(pose[2])
                cy = pose[1] + sv.REPORT_X * math.sin(pose[2])
                b = pose[2] + math.radians(loc['bearing_deg'])
                x, y = cx + loc['range'] * math.cos(b), cy + loc['range'] * math.sin(b)
            else:                    # no TF yet: dog-relative, ids may repeat
                b = math.radians(loc['bearing_deg'])
                x, y = loc['range'] * math.cos(b), loc['range'] * math.sin(b)
            with self.lock:
                new = self.tracker.match(typ, x, y, text) is None
                it = self.tracker.update(typ, x, y, text)
                entry = dict(id=it['id'], type=it['type'], name=it['name'],
                             range=loc['range'], bearing_deg=loc['bearing_deg'],
                             face_deg=loc['face_deg'])
                if it.get('text'):
                    entry['text'] = it['text']
                self.seen[it['id']] = (now, entry)
            if new:
                self.event('SEEN', f'{it["name"]} ({it["type"]}) {loc["range"]:.1f} m, '
                                   f'bearing {loc["bearing_deg"]:.0f} deg, faces '
                                   f'{loc["face_deg"]:.0f} deg' + (f' "{text}"' if text else ''))
            elif text and it['n'] > 1 and it['name'] == text[:60] and it.get('_said') != text:
                it['_said'] = text
                self.event('QR', f'{it["name"]} read: "{text}"')
            if debug_img is not None:
                u1, v1, u2, v2 = map(int, box)
                self.cv2.rectangle(debug_img, (u1, v1), (u2, v2), (255, 0, 255), 2)
                self.cv2.putText(debug_img, it['name'], (u1, max(v1 - 6, 12)),
                                 self.cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)
        if debug_img is not None:
            from sensor_msgs.msg import CompressedImage
            ok, buf = self.cv2.imencode('.jpg', debug_img, [self.cv2.IMWRITE_JPEG_QUALITY, 60])
            if ok:
                m = CompressedImage(format='jpeg', data=buf.tobytes())
                m.header.stamp = self.get_clock().now().to_msg()
                self.debug_pub.publish(m)

    # ------------------------------------------------------------------ outputs
    def publish_seen(self):
        now = time.monotonic()
        keep = self.gp('keep_s')
        with self.lock:
            live = [e for t, e in self.seen.values() if now - t <= keep]
            self.seen = {k: v for k, v in self.seen.items() if now - v[0] <= 5.0}
        self.seen_pub.publish(String(data=json.dumps(live)))

    def event(self, kind, msg):
        line = f'{kind:<8} {msg}'
        self.get_logger().info(line)
        self.event_pub.publish(String(data=line))

    @staticmethod
    def _cpu():
        r = resource.getrusage(resource.RUSAGE_SELF)
        return r.ru_utime + r.ru_stime

    def report_cpu(self):
        cpu, wall = self._cpu(), time.monotonic()
        pct = 100.0 * (cpu - self.cpu0) / max(1e-3, wall - self.wall0)
        fps = self.frames_in / max(1e-3, wall - self.wall0)
        self.cpu0, self.wall0, self.frames_in = cpu, wall, 0
        parts = []
        for k, tm in self.stage_timers.items():
            ms, n = tm.take()
            if n:
                parts.append(f'{k} {ms:.0f} ms x{n}')
        rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0
        self.get_logger().info(f'CPU {pct:.0f}% of one core ({os.cpu_count()} cores), '
                               f'camera {fps:.1f} fps in, peak RAM {rss:.0f} MB | '
                               + (', '.join(parts) or 'no frames yet'))


def main():
    rclpy.init()
    node = SceneSpotter()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
