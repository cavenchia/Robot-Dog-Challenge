## differentiate paper vs real people + QR

import os, sys, time, shutil, threading, cv2, numpy as np
import torch
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from cv_bridge import CvBridge
from ultralytics import YOLO, YOLOWorld
from PIL import Image as PILImage
from transformers import CLIPModel, CLIPProcessor

HERE = os.path.dirname(os.path.abspath(__file__))   # model files live next to this script

# Same prompts as scene_node.py (which detected market well); only the workshop one is changed.
ROOMS = {
    'room_kitchen':    ['a toy kitchen with a stove, sink and microwave'],
    'room_market':     ['a toy shop or supermarket with shelves of toy foods and a shopping cart, has a label Market'],
    'room_medical':    ['a medical station with a first aid kit and medicine'],
    'room_workshop':   ['hand tools such as a hammer, wrench, screwdriver and pliers'],  # no "workbench" -> less wood bias
    'room_electrical': ['an electrical panel with switches and warning signs'],
    'none':            ['plywood walls, wooden floor or an empty corridor'],   # (scene check)
}

# Key objects, 2 steps:
#  1) YOLO-World only PROPOSES boxes (its labels are unreliable on toys, so they are ignored)
#  2) CLIP looks at each cropped box and decides which room's object it is (or 'none')
PROPOSE_NAMES = ['shopping cart', 'shopping basket', 'microwave', 'stove', 'cooking pot',
                 'first aid kit', 'medicine bottle', 'hammer', 'wrench', 'toolbox',
                 'electrical panel', 'warning sign', 'toy', 'box']
OBJECT_PROMPTS = {   # what CLIP compares each crop against - describe the toys as they really look
    'room_market':     ['a toy shopping cart', 'a small plastic shopping trolley', 'a shopping basket',
                        'a sign with the word MARKET',                       # the stand is labelled
                        'a toy shop shelf display with price tags',
                        'toy vegetables and cans in a shop display rack',    # close-ups of the shelves
                        'a sale sign saying 60% off',
                        'a toy cash register with a card reader',            # black unit on the market stand
                        'toy vegetables in white plastic display baskets'],
    'room_kitchen':    ['a toy microwave', 'a toy stove', 'toy pots and pans on a stove',
                        'a toy kitchen sink'],
    'room_medical':    ['a first aid kit', 'a red cross symbol', 'a toy doctor kit', 'medicine bottles'],
    'room_workshop':   ['a toy hammer', 'a toy wrench', 'a toy screwdriver', 'a plastic toy tool set'],
    'room_electrical': ['an electrical panel with switches', 'a high voltage warning sign'],
    'none':            ['a wooden wall', 'a wooden floor', 'a person', 'a blurry photo', 'a cardboard box',
                        'a sheet of OSB chipboard', 'rough particle board texture',    # the arena terrain
                        'a printed poster of a person on a wall', 'a QR code printed on paper',
                        'an office desk with computers', 'a plastic storage box with cables',
                        'metal shelves with lab equipment', 'a small robot car'],     # seen around/outside the arena
}
PROPOSE_CONF = 0.10  # low on purpose: YOLO-World just needs to find candidates, CLIP filters them
MAX_CROPS    = 5     # check at most this many boxes per frame (CPU time)
CROP_MIN_PROB = 0.5  # CLIP prob (summed over that room's prompts) needed to accept a crop
CENTER_CROP  = 0.6   # (1) the full frame + a centre crop of this size are always judged too -> handles close-ups

# Whole-image room check (uses ROOMS prompts)
MIN_PROB     = 0.6                       # same as scene_node.py
ROOM_MIN_PROB = {'room_workshop': 0.8}   # stricter only for the room that over-triggers

# (2) Frame quality gate
BLUR_MIN     = 450.0 # Laplacian variance below this = too blurry -> frame ignored (watch 'sharp=' in the log)
                     # 450 fits phone video scaled to 640 px wide; re-tune for the robot camera
PERSON_OVERLAP = 0.5 # ignore object boxes that are mostly a detected person/poster (survivors are reported separately)
DEPTH_TOPIC  = '/camera/depth/image_raw'   # robot bags (not aligned to colour; only the centre median is used)
TOO_CLOSE_M  = 0.30  # median depth of the image centre below this = close-up -> only full-frame object check

# (3) Voting over time
DECAY        = 0.8   # per processed frame (2 Hz): old evidence halves in ~1.5 s
OBJ_WEIGHT   = 2.0   # evidence from a key object (strong: one clear view of the cart is enough)
SCENE_WEIGHT = 1.0   # evidence from the whole-image room check
NONE_WEIGHT  = 0.5   # evidence for 'none' (weak, so an empty-looking frame doesn't erase a room fast)
ENTER        = 1.5   # a room's score must reach this to be shown ...
SWITCH_MARGIN = 0.5  # ... and beat the currently shown room's score by this much
CONFIRM_FRAMES = 2   # ... in this many analysed frames in a row (blurry skipped frames don't break the run)

# QR codes: read 15x per second in their own thread, separate from the slower room check
QR_HZ        = 15.0
QR_REPEAT_S  = 5.0   # log/publish the same QR text again only after it was out of view this long

# Survivors: printed posters inside the maze count; real people (outside the maze) are ignored
PERSON_CONF  = 0.5
PAPER_MIN    = 0.2   # CLIP 'printed paper' prob >= this -> survivor poster (test video: real <= 0.17, paper >= 0.24)
SMALL_PERSON_H = 100 # boxes shorter than this (px) are usually far-away real people; CLIP is unsure at that size ...
PAPER_MIN_SMALL = 0.5  # ... so they need this much stronger 'paper' evidence
PERSON_PROMPTS = {
    'paper': ['a printed photo of a person on a sheet of paper', 'a poster of a person taped to a wooden wall',
              'a flat paper picture of a man', 'a close-up of a printed picture of a person',
              'a glossy printed photo of a woman in a white coat'],
    'real':  ['a real person standing in a room', 'people walking in an office',
              'a real human standing far away', 'a person sitting at a desk'],
}

# Output: a one-line live status + a history that only shows NEW things. Per-frame details only with --verbose
VERBOSE        = '--verbose' in sys.argv or os.environ.get('SCENE_VERBOSE') == '1'
SURVIVOR_GAP_S = 5.0   # a poster seen again after this many seconds without one = a new survivor sighting
QR_PAIR_S      = 5.0   # a QR read within this many seconds of a survivor sighting belongs to that survivor

def _emb(out):
    # transformers <5 returns a tensor, >=5 returns an output object with the projected embedding in pooler_output
    t = out if torch.is_tensor(out) else out.pooler_output
    return t / t.norm(dim=-1, keepdim=True)

class SceneNode(Node):
    def __init__(self):
        super().__init__('scene_node')
        self.latest = None
        self.bridge = CvBridge()
        self.qr = cv2.QRCodeDetector()
        self.yolo = YOLO(os.path.join(HERE, 'yolov8n.pt'))
        self.clip = CLIPModel.from_pretrained('openai/clip-vit-base-patch32')
        self.proc = CLIPProcessor.from_pretrained('openai/clip-vit-base-patch32')
        self.room_names = list(ROOMS)
        prompts, self.prompt_cls = [], []
        for i, name in enumerate(self.room_names):
            prompts += [f'a photo of {p}' for p in ROOMS[name]]
            self.prompt_cls += [i] * len(ROOMS[name])
        self.prompt_cls = torch.tensor(self.prompt_cls)
        with torch.no_grad():
            t = self.clip.get_text_features(**self.proc(text=prompts, return_tensors='pt', padding=True))
        self.text_emb = _emb(t)
        self.none_idx = self.room_names.index('none')

        # YOLO-World key-object detector. Its text encoder is CLIP ViT-B/32 - the same model loaded above -
        # so we compute the class embeddings here instead of needing the separate 'clip' pip package.
        with torch.no_grad():
            o = self.clip.get_text_features(**self.proc(text=PROPOSE_NAMES, return_tensors='pt', padding=True))
        self.world = YOLOWorld(os.path.join(HERE, 'yolov8s-worldv2.pt'))
        self.world.model.txt_feats = _emb(o).reshape(1, len(PROPOSE_NAMES), -1)
        self.world.model.model[-1].nc = len(PROPOSE_NAMES)
        self.world.model.names = PROPOSE_NAMES

        # CLIP prompts for judging crops
        self.obj_rooms = list(OBJECT_PROMPTS)
        prompts, idx = [], []
        for i, room in enumerate(self.obj_rooms):
            prompts += [f'a photo of {p}' for p in OBJECT_PROMPTS[room]]
            idx += [i] * len(OBJECT_PROMPTS[room])
        self.obj_prompt_room = torch.tensor(idx)
        with torch.no_grad():
            t = self.clip.get_text_features(**self.proc(text=prompts, return_tensors='pt', padding=True))
        self.obj_text_emb = _emb(t)
        self.vote_rooms = self.obj_rooms               # same keys as ROOMS, incl. 'none'
        assert set(self.vote_rooms) == set(self.room_names)
        self.scores = {r: 0.0 for r in self.vote_rooms}
        self.current = None                            # committed room
        self.pending, self.pending_n = None, 0         # room waiting for confirmation
        self.room = 'unknown'
        self.depth, self.depth_t, self.depth_warned = None, 0.0, False

        # Paper-vs-real person prompts
        pp = [f'a photo of {t}' for k in PERSON_PROMPTS for t in PERSON_PROMPTS[k]]
        self.person_is_paper = torch.tensor([k == 'paper' for k in PERSON_PROMPTS for _ in PERSON_PROMPTS[k]])
        with torch.no_grad():
            t = self.clip.get_text_features(**self.proc(text=pp, return_tensors='pt', padding=True))
        self.person_text_emb = _emb(t)

        # QR reading
        self.qr_aruco = cv2.QRCodeDetectorAruco()
        self.latest_qr = None
        self.qr_last_seen = {}                         # text -> time last seen
        self.qr_draw = []                              # (points, text, time) for the debug image
        self.person_boxes = []

        # Status + history state
        self.print_lock = threading.Lock()
        self.tty = sys.stdout.isatty()
        self.t_start = time.time()
        self.survivors_in_view, self.best_paper = 0, 0.0
        self.survivor_last_t, self.sighting, self.sighting_qr = -1e9, 0, None
        self.qr_known = {}                             # QR text -> survivor sighting number (or None)
        self.duplicates = 0                            # sightings that turned out to be an already-seen survivor
        self.last_qr = None                            # (text, time)
        self.status_shown, self.status_t = '', 0.0     # last status line written, and when

        # LISTEN to the camera (works with live dog, rosbag or sim)
        # 3 callback groups + MultiThreadedExecutor (see main): camera input, slow room/survivor check
        # and the fast QR reader run in parallel instead of waiting for each other
        self.cb_input, self.cb_slow, self.cb_qr = (MutuallyExclusiveCallbackGroup() for _ in range(3))
        self.create_subscription(CompressedImage, '/camera/color/image_raw/compressed',
                                 self.on_image, qos_profile_sensor_data, callback_group=self.cb_input)
        self.create_subscription(Image, DEPTH_TOPIC, self.on_depth, qos_profile_sensor_data,
                                 callback_group=self.cb_input)
        # PUBLISH a labelled image you can watch in rqt_image_view
        self.debug_pub = self.create_publisher(Image, '/scene/debug_image', 1)
        self.qr_pub = self.create_publisher(String, '/scene/qr', 10)              # QR text, once per sighting
        self.survivor_pub = self.create_publisher(String, '/scene/survivor', 10)  # 'x1,y1,x2,y2,score' per poster
        self.event_pub = self.create_publisher(String, '/scene/events', 10)       # the history lines
        self.create_timer(1.0 / QR_HZ, self.scan_qr, callback_group=self.cb_qr)
        # Process 2 times per second, not every frame (saves CPU)
        self.create_timer(0.5, self.process, callback_group=self.cb_slow)
        print('Scene node ready, waiting for images...' + ('' if VERBOSE else '  (run with --verbose for per-frame details)'),
              flush=True)
        if not VERBOSE:
            print('--- history (new detections only) ---', flush=True)

    def on_image(self, msg):
        self.latest = msg      # newest frame for the room/survivor check (2 Hz)
        self.latest_qr = msg   # newest frame for the QR reader (10 Hz)

    def on_depth(self, msg):
        self.depth, self.depth_t = msg, time.time()

    def center_depth_m(self):
        """Median depth (m) of the middle of the depth image, or None if no recent depth."""
        if self.depth is None or time.time() - self.depth_t > 1.0:
            if not self.depth_warned:
                self.event('INFO', f'no depth on {DEPTH_TOPIC} - close-up check uses images only')
                self.depth_warned = True
            return None
        d = self.bridge.imgmsg_to_cv2(self.depth, 'passthrough')
        h, w = d.shape[:2]
        c = d[h // 4:3 * h // 4, w // 4:3 * w // 4].astype(np.float32)
        if self.depth.encoding == '16UC1':
            c /= 1000.0                                   # mm -> m
        c = c[np.isfinite(c) & (c > 0)]
        return float(np.median(c)) if c.size > 100 else None

    def process(self):
        if self.latest is None:
            return
        img = cv2.imdecode(np.frombuffer(self.latest.data, np.uint8), cv2.IMREAD_COLOR)
        self.latest = None
        raw = img.copy()          # clean frame for analysis; boxes/text are drawn only on img (debug view)

        # QR codes found by scan_qr in the last second
        for pts, text, t in self.qr_draw:
            if time.time() - t < 1.0:
                cv2.polylines(img, [pts.astype(np.int32)], True, (255, 0, 255), 3)
                cv2.putText(img, f'QR {text}', tuple(pts[0].astype(int)), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 255), 2)

        # People: printed poster (= survivor) or real person outside the maze (ignored)
        self.person_boxes = self.check_people(raw, img)

        # (2) Quality gate: blurry frames add no evidence (scores just decay)
        sharp = cv2.Laplacian(cv2.cvtColor(cv2.resize(raw, (320, 240)), cv2.COLOR_BGR2GRAY), cv2.CV_64F).var()
        depth = self.center_depth_m()
        close = depth is not None and depth < TOO_CLOSE_M
        quality = f'sharp={sharp:.0f}' + (f' depth={depth:.2f}m' if depth is not None else '')
        if sharp < BLUR_MIN:
            for r in self.scores:                         # old evidence still ages, so stale rooms fade
                self.scores[r] *= DECAY
            self.dbg(f'Skip frame: blurry ({quality})')
        else:
            evidence = self.frame_evidence(raw, img, close)
            self.vote(evidence, quality + (' CLOSE-UP' if close else ''))

        self.draw_status(img)
        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(img, 'bgr8'))
        self.show_status()

    def check_people(self, raw, img):
        """Detect people, then CLIP decides printed poster (survivor) vs real person. Returns all person boxes."""
        h, w = raw.shape[:2]
        boxes, crops = [], []
        for box in self.yolo(raw, classes=[0], verbose=False)[0].boxes:
            if float(box.conf) < PERSON_CONF:
                continue
            x1, y1, x2, y2 = map(int, box.xyxy[0])
            px, py = int(0.3 * (x2 - x1)), int(0.15 * (y2 - y1))     # include paper edge / wall around it
            crop = raw[max(y1 - py, 0):min(y2 + py, h), max(x1 - px, 0):min(x2 + px, w)]
            boxes.append((x1, y1, x2, y2))
            crops.append(PILImage.fromarray(cv2.cvtColor(crop, cv2.COLOR_BGR2RGB)))
        self.survivors_in_view, self.best_paper = 0, 0.0
        if not boxes:
            return []
        with torch.no_grad():
            im = _emb(self.clip.get_image_features(**self.proc(images=crops, return_tensors='pt')))
        paper = (100 * im @ self.person_text_emb.T).softmax(-1)[:, self.person_is_paper].sum(-1)
        for (x1, y1, x2, y2), p in zip(boxes, paper.tolist()):
            if p >= (PAPER_MIN if y2 - y1 >= SMALL_PERSON_H else PAPER_MIN_SMALL):
                self.dbg(f'SURVIVOR (poster, paper {p:.2f}) at pixels ({x1},{y1})-({x2},{y2})')
                self.survivors_in_view += 1
                self.best_paper = max(self.best_paper, p)
                self.survivor_pub.publish(String(data=f'{x1},{y1},{x2},{y2},{p:.2f}'))
                cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 3)
                cv2.putText(img, f'SURVIVOR {p:.2f}', (x1, max(y1 - 8, 15)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            else:
                self.dbg(f'Real person ignored (paper {p:.2f}) at pixels ({x1},{y1})-({x2},{y2})')
                cv2.rectangle(img, (x1, y1), (x2, y2), (0, 0, 255), 1)
                cv2.putText(img, f'real person {p:.2f}', (x1, max(y1 - 8, 15)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
        if self.survivors_in_view:
            self.on_survivor_seen()
        return boxes

    def scan_qr(self):
        """10 Hz: try to read QR codes. Blurry frames often fail, so trying many frames matters most."""
        if self.latest_qr is None:
            return
        img = cv2.imdecode(np.frombuffer(self.latest_qr.data, np.uint8), cv2.IMREAD_COLOR)
        self.latest_qr = None
        for text, pts in self.decode_qr(img):
            now = time.time()
            self.qr_draw = [(pts, text, now)] + [d for d in self.qr_draw if now - d[2] < 1.0][:4]
            if now - self.qr_last_seen.get(text, -1e9) > QR_REPEAT_S:
                self.dbg(f'QR: "{text}"')
                self.qr_pub.publish(String(data=text))
            self.qr_last_seen[text] = now
            self.last_qr = (text, now)
            self.on_qr_read(text, now)
        self.show_status()

    def decode_qr(self, img):
        """Return [(text, corner points)]. Two OpenCV detectors, then a 3x upscaled + sharpened retry."""
        for det in (self.qr, self.qr_aruco):
            ok, texts, pts, _ = det.detectAndDecodeMulti(img)
            if ok and any(texts):
                return [(t, p) for t, p in zip(texts, pts) if t]
        found = []
        for det in (self.qr, self.qr_aruco):                 # located but not readable -> zoom in and retry
            ok, pts = det.detectMulti(img)
            if not ok:
                continue
            for p in pts:
                x, y, bw, bh = cv2.boundingRect(p.astype(np.float32))
                m = int(0.2 * max(bw, bh))
                roi = img[max(y - m, 0):y + bh + m, max(x - m, 0):x + bw + m]
                if roi.size == 0:
                    continue
                g = cv2.cvtColor(cv2.resize(roi, None, fx=3, fy=3, interpolation=cv2.INTER_CUBIC), cv2.COLOR_BGR2GRAY)
                g = cv2.addWeighted(g, 1.8, cv2.GaussianBlur(g, (0, 0), 3), -0.8, 0)   # sharpen
                t, _, _ = self.qr.detectAndDecode(g)
                if t:
                    found.append((t, p))
            if found:
                break
        return found

    def frame_evidence(self, raw, img, close):
        """Per-room evidence from this frame: key objects (incl. full frame/centre crop) + whole-image scene."""
        h, w = raw.shape[:2]
        # Grey out survivors/posters so they can't count as room objects (they are handled separately)
        if self.person_boxes:
            raw = raw.copy()
            for x1, y1, x2, y2 in self.person_boxes:
                raw[y1:y2, x1:x2] = 128
        # (1) Always judge the full frame and a centre crop: in a close-up the object IS the frame
        cw, ch = int(w * CENTER_CROP), int(h * CENTER_CROP)
        cx1, cy1 = (w - cw) // 2, (h - ch) // 2
        rects = [(0, 0, w, h), (cx1, cy1, cx1 + cw, cy1 + ch)]
        # YOLO-World box proposals - skipped in a close-up (boxes are meaningless there)
        boxes = [] if close else self.world.predict(raw, conf=PROPOSE_CONF, verbose=False)[0].boxes
        for box in sorted(boxes, key=lambda b: -float(b.conf))[:MAX_CROPS]:
            x1, y1, x2, y2 = map(int, box.xyxy[0])
            if x2 - x1 < 32 or y2 - y1 < 32:
                continue
            area = (x2 - x1) * (y2 - y1)
            if any(max(0, min(x2, X2) - max(x1, X1)) * max(0, min(y2, Y2) - max(y1, Y1)) > PERSON_OVERLAP * area
                   for X1, Y1, X2, Y2 in self.person_boxes):
                continue
            px, py = (x2 - x1) // 10, (y2 - y1) // 10           # a bit of context around the object
            x1, y1, x2, y2 = max(x1 - px, 0), max(y1 - py, 0), min(x2 + px, w), min(y2 + py, h)
            rects.append((x1, y1, x2, y2))
            cv2.rectangle(img, (x1, y1), (x2, y2), (160, 160, 160), 1)   # grey = candidate
        crops = [PILImage.fromarray(cv2.cvtColor(raw[y1:y2, x1:x2], cv2.COLOR_BGR2RGB)) for x1, y1, x2, y2 in rects]
        with torch.no_grad():   # one CLIP pass for all crops; crop 0 (full frame) is reused for the scene check
            im = _emb(self.clip.get_image_features(**self.proc(images=crops, return_tensors='pt')))

        ev = {r: 0.0 for r in self.vote_rooms}
        # Key objects
        p = (100 * im @ self.obj_text_emb.T).softmax(-1)           # [crops, prompts]
        room_p = torch.zeros(len(crops), len(self.obj_rooms)).index_add_(1, self.obj_prompt_room, p)
        for c in range(len(crops)):
            r = int(room_p[c].argmax())
            room, prob = self.obj_rooms[r], float(room_p[c, r])
            if room != 'none' and prob > CROP_MIN_PROB:
                ev[room] = max(ev[room], OBJ_WEIGHT * prob)
                if c >= 2:                                         # real box: highlight it
                    x1, y1, x2, y2 = rects[c]
                    cv2.rectangle(img, (x1, y1), (x2, y2), (255, 128, 0), 3)
                    cv2.putText(img, f'{room} {prob:.2f}', (x1, max(y1 - 8, 15)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 128, 0), 2)
        # Whole-image scene check (not in close-ups: a close-up shows no room)
        if not close:
            sims = (im[0:1] @ self.text_emb.T)[0]
            cls = torch.full((len(self.room_names),), -1.0)
            cls = cls.scatter_reduce(0, self.prompt_cls, sims, reduce='mean', include_self=False)
            probs = (100 * cls).softmax(0)
            best = int(probs.argmax())
            name, prob = self.room_names[best], float(probs[best])
            if name == 'none':
                ev['none'] += NONE_WEIGHT * prob
            elif prob > ROOM_MIN_PROB.get(name, MIN_PROB):
                ev[name] += SCENE_WEIGHT * prob
        return ev

    def vote(self, ev, quality):
        """(3) Decaying score per room; switch the shown room only on a clear, sustained lead."""
        for r in self.scores:
            self.scores[r] = DECAY * self.scores[r] + ev[r]
        top = max(self.scores, key=self.scores.get)
        cur = self.scores[self.current] if self.current else 0.0
        if top != self.current and self.scores[top] >= ENTER and self.scores[top] > cur + SWITCH_MARGIN:
            self.pending_n = self.pending_n + 1 if top == self.pending else 1
            self.pending = top
            if self.pending_n >= CONFIRM_FRAMES:
                self.event('ROOM', f'{self.current or "start"} -> {top}')
                self.current, self.pending, self.pending_n = top, None, 0
        else:
            self.pending, self.pending_n = None, 0
        if self.current:
            self.room = f'{self.current} {self.scores[self.current]:.1f}'
        sc = ' '.join(f'{r.replace("room_", "")}={v:.1f}' for r, v in self.scores.items() if v >= 0.05)
        evs = ' '.join(f'{r.replace("room_", "")}+{v:.2f}' for r, v in ev.items() if v > 0)
        self.dbg(f'[{quality}] evidence: {evs or "-"} | scores: {sc or "-"} -> {self.room}')

    # ---------------- reporting ----------------
    def dbg(self, msg):
        """Per-frame detail: only shown with --verbose."""
        if VERBOSE:
            self.get_logger().info(msg)

    def event(self, kind, msg):
        """One history line: printed once, published on /scene/events."""
        t = time.time() - self.t_start
        line = f'{int(t // 60):02d}:{t % 60:04.1f}  {kind:<8} {msg}'
        self.event_pub.publish(String(data=line))
        with self.print_lock:
            if VERBOSE:
                self.get_logger().info('EVENT ' + line)
            else:
                print(('\r\033[K' if self.tty else '') + line, flush=True)
            self.status_shown, self.status_t = '', 0.0     # status was wiped: redraw it now
        self.show_status()

    def status_text(self):
        room = self.current or 'unknown'
        if self.last_qr and time.time() - self.last_qr[1] < 3.0:
            qr = f'"{self.last_qr[0]}"'
        else:
            qr = '-'
        surv = f'YES ({self.best_paper:.2f})' if self.survivors_in_view else '-'
        return f'ROOM {room} | QR {qr} | SURVIVOR {surv}'

    def show_status(self):
        """Rewrite one status line in place (terminal only)."""
        if VERBOSE or not self.tty:
            return
        totals = f'   [survivors {self.sighting - self.duplicates}, QR codes {len(self.qr_known)}]'
        line = '> ' + self.status_text() + totals
        # never wider than the terminal: a wrapped line can't be overwritten and would pile up
        width = shutil.get_terminal_size((80, 20)).columns
        line = line[:max(width - 1, 10)]
        now = time.time()
        with self.print_lock:
            # redraw only when something changed, and at most 4 times a second
            if line == self.status_shown or now - self.status_t < 0.25:
                return
            self.status_shown, self.status_t = line, now
            sys.stdout.write('\r\033[K' + line)
            sys.stdout.flush()

    def draw_status(self, img):
        """Same status as a dark banner on top of the debug image."""
        cv2.rectangle(img, (0, 0), (img.shape[1], 34), (0, 0, 0), -1)
        cv2.putText(img, self.status_text(), (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

    def on_survivor_seen(self):
        """A poster is in view: start a new sighting if none was seen for SURVIVOR_GAP_S."""
        now = time.time()
        if now - self.survivor_last_t > SURVIVOR_GAP_S:
            self.sighting += 1
            self.sighting_qr = None
            self.event('SURVIVOR', f'#{self.sighting} printed poster seen (paper {self.best_paper:.2f})')
            # QR read just before the poster was recognised? attach it
            if self.last_qr and now - self.last_qr[1] < QR_PAIR_S:
                self.pair_qr(self.last_qr[0])
        self.survivor_last_t = now

    def on_qr_read(self, text, now):
        if text not in self.qr_known:
            self.qr_known[text] = None
            if now - self.survivor_last_t < QR_PAIR_S:
                self.pair_qr(text)
            else:
                self.event('QR', f'"{text}" (no survivor poster recognised nearby yet)')
        elif now - self.survivor_last_t < QR_PAIR_S and self.sighting_qr is None:
            self.pair_qr(text)                             # known code, new sighting -> same survivor again?

    def pair_qr(self, text):
        """QR codes are placed next to survivors: link the code to the current sighting (once)."""
        if self.sighting_qr is not None or self.sighting == 0:
            return
        self.sighting_qr = text
        first = self.qr_known.get(text)
        if first is None:
            self.qr_known[text] = self.sighting
            self.event('QR', f'"{text}" next to survivor #{self.sighting}')
        elif first != self.sighting:
            self.duplicates += 1
            self.event('QR', f'"{text}" again: survivor #{self.sighting} is the same as survivor #{first}')

def main():
    rclpy.init()
    ex = MultiThreadedExecutor(num_threads=3)
    node = SceneNode()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:      # Ctrl+C: exit quietly
        pass
    if not VERBOSE:
        print()
    ex.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()

if __name__ == '__main__':
    main()