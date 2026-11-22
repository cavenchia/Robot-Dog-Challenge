#!/usr/bin/env python3
## scene_new: scene understanding + survivor search for the Lite3, rewritten from scratch (CPU-light)
##
## Design (runs next to SLAM + Nav2 + exploration on a weak CPU):
##   LOCAL (always, OpenCV/numpy only - no PyTorch loaded):
##     - JPEG decoded at half size (DCT scaling, ~2 ms), latest frame only, ~2 Hz; frames taken while
##       the dog turns fast (from TF) are skipped before any work
##     - QR codes read at full resolution (faster while a survivor/QR is near)
##     - cheap cues: yellow warning triangles, faces on posters, "props in view" colour score
##     - depth (not aligned to colour) mapped to colour pixels with both intrinsics -> arena cell via TF
##   BRAIN (judges a view; one query at a time, only for NEW, sharp views):
##     - vlm : course VLM gateway http://192.168.10.141:8000/analyze (zero local CPU; needs RI_network + group id)
##     - clip: local CLIP fallback, loaded lazily only if the VLM is unreachable (2 threads, ~1 query / 1.5 s)
##     - auto: vlm when /health answers; otherwise clip with --bag, or none on the robot (QR keeps working);
##             re-checked every 30 s
##   VOTING: room type per 1.02 m arena cell; survivors / hazards / objects merged by position
##   REPORT: M01-M05 JSON to the scoring server (only the latest valid submission per task counts);
##           server replies (practice mode: true/false per field) are logged and shown in the viewer
##   VIEW:  /scene/debug_image (+ /compressed)  annotated camera view (room, survivor, QR text, tasks)
##          /scene/markers   MarkerArray in the map: room per cell, survivors, hazards, objects, QR text
##          /scene/status    JSON (latched) -> history viewer in another terminal:  scene_new.py --viewer
##
## Run on the robot (group computer, while SLAM/Nav2/exploration run):
##     python3 scene_new.py --group=group14_XXXX               reports to the scoring server
##     python3 scene_new.py --group=group14_XXXX --dry-run     VLM used, nothing reported
##   laptop (same ROS_DOMAIN_ID):  python3 scene_new.py --viewer --rviz
##
## Test with a rosbag - 3 terminals (each: source ROS; export ROS_LOCALHOST_ONLY=1 so the real dog is not touched)
##   T1  python3 scene_new.py --bag [--group=group14_XXXX]     node on sim time; dry run unless --report
##   T2  ros2 bag play ~/bags/<bag> --clock                    (restarting the bag is fine)
##   T3  python3 scene_new.py --viewer --rviz                  history/task table here + RViz window
##   Off RI_network the VLM is unreachable, so --bag falls back to local CLIP (slower, weaker; for testing only).
##   Logs: ~/scene_reports.jsonl (every submission + server reply), ~/scene_new_history.jsonl (events)
## Options (argument or environment variable):
##   --group=group##_XXXX   SCENE_GROUP_ID     team id + PIN (same for the VLM gateway and the scoring server)
##   --url=...              SCENE_REPORT_URL   http://192.168.10.141:8001/task_report
##   --vlm=...              SCENE_VLM_URL      http://192.168.10.141:8000
##   --brain=auto|vlm|clip|none  SCENE_BRAIN   who judges views (default auto)
##   --m01-label=medical_kit     SCENE_M01_LABEL   object M01 asks for ('' = best object of any label)
##   --m03-room=kitchen          SCENE_M03_ROOM    room of the M03 survivor ('' = the survivor with a QR / first)
##   --start=x,y,yaw        SCENE_START        start cell centre pose in the map frame (default 0,0,0)
##   --frame=map            SCENE_ARENA_FRAME
##   --hz=2                 SCENE_HZ           local analysis rate
##   --arena-max=8          SCENE_ARENA_MAX    positions farther than this (m) from the start = odometry jump, ignored
##   --report                                  with --bag: really POST to the scoring server
##   --verbose                                 print every brain answer

import os, sys, re, json, math, time, uuid, queue, threading, subprocess, urllib.request, urllib.error
from collections import Counter, deque


def _arg(name, env, default):
    for a in sys.argv[1:]:
        if a.startswith(f'--{name}='):
            return a.split('=', 1)[1]
    return os.environ.get(env, default)


def _flag(name, env=None):
    return f'--{name}' in sys.argv or (env is not None and os.environ.get(env) == '1')


import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.parameter import Parameter
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image, CameraInfo
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from tf2_ros import Buffer, TransformListener
from rclpy.serialization import deserialize_message

# ---------------- configuration ----------------
GROUP_ID    = _arg('group', 'SCENE_GROUP_ID', '')
GROUP_RE    = re.compile(r'group\d{2}_[A-Za-z0-9]{4}')
BAG         = _flag('bag')
DRY_RUN     = _flag('dry-run', 'SCENE_DRY_RUN') or not GROUP_RE.fullmatch(GROUP_ID) or (BAG and not _flag('report'))
REPORT_URL  = _arg('url', 'SCENE_REPORT_URL', 'http://192.168.10.141:8001/task_report')
VLM_URL     = _arg('vlm', 'SCENE_VLM_URL', 'http://192.168.10.141:8000').rstrip('/')
BRAIN_MODE  = _arg('brain', 'SCENE_BRAIN', 'auto')
REPORT_LOG  = os.path.expanduser(_arg('report-log', 'SCENE_REPORT_LOG', '~/scene_reports.jsonl'))
HISTORY_LOG = os.path.expanduser(_arg('history-log', 'SCENE_HISTORY_LOG', '~/scene_new_history.jsonl'))
ARENA_FRAME = _arg('frame', 'SCENE_ARENA_FRAME', 'map')
START       = [float(v) for v in _arg('start', 'SCENE_START', '0,0,0').split(',')]
HZ          = float(_arg('hz', 'SCENE_HZ', '2'))
VERBOSE     = _flag('verbose', 'SCENE_VERBOSE')

SCENE_TYPES   = ['kitchen', 'market', 'workshop', 'clinic', 'cleaning_room']
OBJECT_LABELS = ['medical_kit', 'hand_tools', 'food', 'water', 'utensils']
HAZARD_LABELS = ['high_voltage', 'radioactive', 'chemical', 'biological', 'flammable']
TASKS = {'M01': 'object', 'M02': 'hazard', 'M03': 'survivor', 'M04': 'qr', 'M05': 'survivor'}
M01_LABEL = _arg('m01-label', 'SCENE_M01_LABEL', 'medical_kit')
M03_ROOM  = _arg('m03-room', 'SCENE_M03_ROOM', 'kitchen')
assert M01_LABEL in OBJECT_LABELS + [''], f'--m01-label must be one of {OBJECT_LABELS} or empty'
assert M03_ROOM in SCENE_TYPES + [''], f'--m03-room must be one of {SCENE_TYPES} or empty'
LABEL_ROOM_HINT = {'medical_kit': 'clinic', 'hand_tools': 'workshop', 'food': 'market', 'utensils': 'kitchen'}
CUE_WORDS = {'kitchen': 'kitchen', 'cook': 'kitchen', 'market': 'market', 'shop': 'market', 'store': 'market',
             'supermarket': 'market', 'grocery': 'market', 'workshop': 'workshop', 'garage': 'workshop',
             'tool': 'workshop', 'clinic': 'clinic', 'medical': 'clinic', 'hospital': 'clinic', 'doctor': 'clinic',
             'nurse': 'clinic', 'cleaning': 'cleaning_room', 'laundry': 'cleaning_room', 'janitor': 'cleaning_room'}

# Arena geometry
CELL        = 1.02   # m between cell centres
NEAR_M      = 2.5    # depth beyond this is outside the cell being looked at (lab clutter over the walls)
DEFAULT_M   = 1.0    # assumed range when depth has no value
VIEW_MIN_M, VIEW_MAX_M = 0.5, 2.0   # range used to pick the cell a view looks into
PULLBACK_M  = 0.3    # things on walls sit on a cell border: step back towards the robot into the cell
MERGE_M     = 0.8    # same label closer than this = the same thing
ARENA_MAX_M = float(_arg('arena-max', 'SCENE_ARENA_MAX', '8'))   # |x| or |y| beyond this = bad pose, ignored

# Local loop / CPU
TURN_MAX_DPS   = 35.0   # camera turning faster than this -> frame skipped (blur, wrong cell)
BLUR_MIN       = 40.0   # Laplacian variance on the 320x240 grey image (blank grey boards are ~20-60: also useless)
QR_HZ, QR_HZ_ACTIVE, QR_ACTIVE_S = 2.0, 5.0, 6.0
FACE_EVERY     = 2      # run the face cue every Nth analysed frame

# Brain
VLM_TIMEOUT_S  = 15.0
VLM_MIN_GAP_S  = 2.0    # between VLM queries (the gateway rate-limits: HTTP 429 at ~1 query / 2.5 s)
CLIP_MIN_GAP_S = 1.5    # between local CLIP queries (CPU)
CLIP_THREADS   = 2
REVISIT_S      = 30.0   # the same cell from the same heading is judged again only after this ...
HEADING_BIN    = 45.0   # ... heading bins in degrees
SAME_VIEW_DIFF = 6.0    # mean grey change of a 32x24 thumbnail below this = same view as the last query
OTHER_VIEW_DIFF = 14.0  # ... above this vs. the last query of the same cell+heading = worth judging again
VLM_WEIGHT, CLIP_WEIGHT = 1.0, 0.6

# Voting / confirmation
ROOM_ENTER  = 1.3       # a cell's room score must reach this (= two confident VLM views) ...
ROOM_MARGIN = 0.4       # ... and beat the runner-up by this
CONFIRM_N   = {'vlm': 1, 'clip': 2}   # sightings before a survivor/hazard/object is reported ...
CONFIRM_SCORE = 0.85                  # ... or one sighting this sure (CLIP poster prob; posters are seen briefly)
QR_PAIR_M   = 1.2       # a QR this close to a survivor belongs to it
MIN_RESEND_S = 2.0

ROOM_COLORS = {'kitchen': (1.0, 0.55, 0.0), 'market': (0.2, 0.8, 0.2), 'workshop': (0.55, 0.35, 0.2),
               'clinic': (1.0, 0.2, 0.2), 'cleaning_room': (0.2, 0.6, 1.0), 'none': (0.5, 0.5, 0.5)}

cv2.setNumThreads(1)
try:
    os.nice(int(os.environ.get('SCENE_NICE', '10')))   # SLAM/Nav2 win when the CPU is busy
except OSError:
    pass


# ---------------- helpers ----------------
def cell_of(xy):
    return (round(round(xy[0] / CELL) * CELL, 2) + 0.0, round(round(xy[1] / CELL) * CELL, 2) + 0.0)


def map_to_arena(x, y):
    dx, dy = x - START[0], y - START[1]
    c, s = math.cos(START[2]), math.sin(START[2])
    return (c * dx + s * dy, -s * dx + c * dy)


def arena_to_map(x, y):
    c, s = math.cos(START[2]), math.sin(START[2])
    return (START[0] + c * x - s * y, START[1] + s * x + c * y)


def tf_matrix(tr):
    q, t = tr.transform.rotation, tr.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return R, np.array([t.x, t.y, t.z])


def cue_scene(text):
    hits = [(m.start(), CUE_WORDS[m.group(1)]) for m in
            re.finditer(r'\b(' + '|'.join(CUE_WORDS) + r')', (text or '').lower())]
    return min(hits)[1] if hits else None


def validate(p, check_group=True):
    """Why the scoring server would reject this payload, or None."""
    if check_group and not GROUP_RE.fullmatch(p['group_id']):
        return 'group_id must look like group##_XXXX'
    tt = TASKS.get(p['task_id'])
    if p['task_type'] != tt:
        return f'{p["task_id"]} must have task_type {tt}'
    st, lb, pos, msg = p['scene_type'], p['label'], p['pos'], p['message']
    if st not in SCENE_TYPES + ['']:
        return f'invalid scene_type {st!r}'
    if tt != 'qr' and not st:
        return 'scene_type not known yet'
    allowed = {'object': OBJECT_LABELS, 'hazard': HAZARD_LABELS}.get(tt)
    if allowed is not None and lb not in allowed:
        return f'invalid label {lb!r}'
    if allowed is None and lb != '':
        return 'label must be ""'
    if tt == 'qr':
        if pos is not None:
            return 'qr pos must be null'
        if not msg:
            return 'empty QR message'
    else:
        if not (isinstance(pos, list) and len(pos) == 2 and all(math.isfinite(v) for v in pos)):
            return 'pos must be [x, y]'
        if msg != '':
            return 'message must be ""'
    return None


def norm_box(b, w, h):
    """VLM box [x1,y1,x2,y2] as fractions (0-1) or per-mille (0-1000) -> pixel box, or None."""
    try:
        b = [float(v) for v in b][:4]
        if len(b) != 4:
            return None
        s = 1000.0 if max(b) > 1.5 else 1.0
        x1, y1, x2, y2 = b[0] / s * w, b[1] / s * h, b[2] / s * w, b[3] / s * h
        x1, x2 = sorted((max(0, min(w, x1)), max(0, min(w, x2))))
        y1, y2 = sorted((max(0, min(h, y1)), max(0, min(h, y2))))
        return (x1, y1, x2, y2) if x2 - x1 > 2 and y2 - y1 > 2 else None
    except (TypeError, ValueError):
        return None


# ---------------- tracked things ----------------
class Thing:
    def __init__(self, kind, label, now):
        self.kind, self.label, self.pts, self.n, self.score = kind, label, [], 0, 0.0
        self.first = self.last = now
        self.rooms, self.qr, self.id = Counter(), None, 0

    def xy(self):
        return tuple(np.median(np.array(self.pts), axis=0)) if self.pts else None

    def cell(self):
        c = self.xy()
        return None if c is None else cell_of(c)


class Things:
    def __init__(self, kind):
        self.kind, self.items, self.count = kind, [], 0

    def add(self, label, xy, weight, now, room):
        best, bd = None, MERGE_M
        for t in self.items:
            c = t.xy()
            if t.label == label and xy is not None and c is not None:
                d = math.hypot(xy[0] - c[0], xy[1] - c[1])
                if d < bd:
                    best, bd = t, d
        if best is None:
            best = Thing(self.kind, label, now)
            self.count += 1
            best.id = self.count
            self.items.append(best)
        if xy is not None:
            best.pts = (best.pts + [tuple(xy)])[-40:]
        best.n += 1
        best.score += weight
        best.last = now
        if room and room != 'none':
            best.rooms[room] += weight
        return best


# ---------------- brains ----------------
VLM_PROMPT = """You are the eyes of a search-and-rescue robot dog in a competition maze.
The maze is made of 1 m cells with plywood (OSB) or grey board walls. Some cells are "rooms" furnished with
toy/miniature props. Props represent the real things (a toy stove = a kitchen). The camera is low (30 cm).
Judge ONLY the inside of the maze cell(s) close to the camera. IGNORE everything outside or above the maze walls:
the lab/office, desks, chairs, real people, other robots.

Answer with ONE JSON object, no markdown, exactly these keys:
{"scene_type": one of "kitchen","market","workshop","clinic","cleaning_room","none",
 "scene_confidence": number 0-1,
 "objects": list of the visible items from "medical_kit","hand_tools","food","water","utensils" (may be empty),
 "object_boxes": {label: [x1,y1,x2,y2]} for each listed object,
 "hazard": one of "high_voltage","radioactive","chemical","biological","flammable","other","none"
           (a yellow triangular warning sign; "other" = a warning sign that is none of the five),
 "hazard_box": [x1,y1,x2,y2] or null,
 "survivor": true if a PRINTED PHOTO / POSTER of a person is on a wall inside the maze (not a real person),
 "survivor_box": [x1,y1,x2,y2] or null,
 "evidence": short string}
Boxes are fractions of the image width/height (0-1). Room hints: kitchen = toy stove, sink, microwave, pots;
market = shop shelves, toy food for sale, shopping cart/basket, cash register; workshop = tool bench, hammer,
wrench, screwdriver; clinic = first aid kit, medicine, red cross, doctor kit; cleaning_room = mop, bucket,
broom, cleaning sprays. Plain walls, corridors, terrain blocks/ramps/stairs/curtains = "none"."""


def vlm_health():
    try:
        with urllib.request.urlopen(VLM_URL + '/health', timeout=2.0) as r:
            return r.status == 200
    except Exception:
        return False


def vlm_ask(jpeg):
    """POST /analyze (multipart: group_id, prompt, image) -> parsed dict, or raises."""
    b = uuid.uuid4().hex
    parts = []
    for k, v in (('group_id', GROUP_ID), ('prompt', VLM_PROMPT)):
        parts.append(f'--{b}\r\nContent-Disposition: form-data; name="{k}"\r\n\r\n{v}\r\n'.encode())
    parts += [f'--{b}\r\nContent-Disposition: form-data; name="image"; filename="view.jpg"\r\n'
              f'Content-Type: image/jpeg\r\n\r\n'.encode(), jpeg, f'\r\n--{b}--\r\n'.encode()]
    req = urllib.request.Request(VLM_URL + '/analyze', data=b''.join(parts),
                                 headers={'Content-Type': f'multipart/form-data; boundary={b}'})
    try:
        with urllib.request.urlopen(req, timeout=VLM_TIMEOUT_S) as r:
            rep = json.loads(r.read().decode('utf-8', 'replace'))
    except urllib.error.HTTPError as e:
        retry = e.headers.get('retry-after') if e.headers else None
        raise RuntimeError(f'HTTP {e.code}' + (f' retry-after {retry}' if retry else '')) from None
    if not rep.get('success', True):
        raise RuntimeError(str(rep.get('error') or rep)[:120])
    res = rep.get('result')
    if isinstance(res, dict):
        return res
    s = str(res or '')
    i, j = s.find('{'), s.rfind('}')
    if i < 0 or j < i:
        raise RuntimeError(f'no JSON in answer: {s[:80]!r}')
    return json.loads(s[i:j + 1])


class ClipBrain:
    """Local fallback. Loaded on first use only (PyTorch is never imported if the VLM works)."""
    ROOMS = {
        'kitchen': ['a toy kitchen with a stove, sink and microwave', 'toy pots and pans on a toy stove'],
        'market': ['a toy shop with shelves of toy food and a shopping cart', 'a toy cash register in a shop'],
        'clinic': ['a medical station with a first aid kit and medicine', 'a red cross first aid kit'],
        'workshop': ['toy hand tools such as a hammer, wrench and screwdriver', 'a toy tool bench'],
        'cleaning_room': ['a mop, a bucket and a broom', 'spray bottles of cleaning products'],
        'none': ['plywood walls and a wooden floor', 'an empty corridor with grey walls', 'a grey board wall',
                 'a sheet of OSB chipboard', 'wooden blocks and ramps', 'an office with desks and chairs',
                 'a cloth curtain', 'a printed poster of a person on a wall', 'a QR code on a wall'],
    }
    LABELS = {
        'medical_kit': ['a first aid kit', 'a red first aid bag with a white cross', 'a toy doctor kit'],
        'hand_tools': ['a toy hammer', 'a toy wrench', 'a set of toy hand tools'],
        'food': ['toy fruit and vegetables', 'toy bread and cheese', 'canned food'],
        'water': ['a bottle of drinking water', 'a pack of plastic water bottles'],
        'utensils': ['toy pots and pans', 'cooking utensils, plates and cutlery'],
        'none': ['a wooden wall', 'a grey wall', 'a wooden floor', 'an empty shelf', 'a person',
                 'a QR code', 'a yellow warning sign', 'a blurry photo', 'a toy stove'],
    }
    HAZARDS = {
        'high_voltage': ['a yellow warning triangle with a black lightning bolt'],
        'radioactive': ['a yellow warning triangle with the radiation trefoil symbol'],
        'biological': ['a yellow warning triangle with the biohazard symbol'],
        'chemical': ['a yellow warning triangle with a chemical hazard symbol', 'a toxic warning sign with a skull'],
        'flammable': ['a warning sign with a flame symbol'],
        'other': ['a yellow warning triangle with an exclamation mark', 'a magnetic field warning sign',
                  'a laser warning sign', 'a radio wave warning sign', 'a wooden wall', 'a toy'],
    }
    PERSON = {'paper': ['a printed photo of a person on a sheet of paper', 'a poster of a person on a wall'],
              'real': ['a real person in a room', 'people sitting at desks in an office'],
              'other': ['a QR code printed on a sheet of paper', 'a white paper sign with a black square pattern',
                        'a plywood wall', 'an empty corridor', 'a metal staircase', 'a yellow warning sign']}

    def __init__(self):
        import torch
        from transformers import CLIPModel, CLIPProcessor
        torch.set_num_threads(CLIP_THREADS)
        torch.set_num_interop_threads(1)
        self.torch = torch
        self.model = CLIPModel.from_pretrained('openai/clip-vit-base-patch32').eval()
        self.proc = CLIPProcessor.from_pretrained('openai/clip-vit-base-patch32')
        self.banks = {k: self.bank(getattr(self, k)) for k in ('ROOMS', 'LABELS', 'HAZARDS', 'PERSON')}

    def _norm(self, out):
        t = out if self.torch.is_tensor(out) else out.pooler_output
        return t / t.norm(dim=-1, keepdim=True)

    def bank(self, d):
        names, prompts, idx = list(d), [], []
        for i, k in enumerate(names):
            prompts += d[k]
            idx += [i] * len(d[k])
        with self.torch.no_grad():
            emb = self._norm(self.model.get_text_features(**self.proc(text=prompts, return_tensors='pt', padding=True)))
        return names, emb, self.torch.tensor(idx)

    def probs(self, im, bank):
        names, emb, idx = bank
        p = (100 * im @ emb.T).softmax(-1)
        return names, self.torch.zeros(len(im), len(names)).index_add_(1, idx, p)

    def ask(self, img, signs, faces):
        from PIL import Image as PILImage
        h, w = img.shape[:2]
        strips = [(0, 0, w // 2, h), (w // 4, 0, 3 * w // 4, h), (w // 2, 0, w, h)]   # posters, no face needed
        faces = list(faces) + strips
        crops = [img, img[h // 5:4 * h // 5, w // 5:4 * w // 5]] + \
                [img[int(y1):int(y2), int(x1):int(x2)] for x1, y1, x2, y2 in signs + faces]
        pil = [PILImage.fromarray(cv2.cvtColor(c, cv2.COLOR_BGR2RGB)) for c in crops]
        with self.torch.no_grad():
            im = self._norm(self.model.get_image_features(**self.proc(images=pil, return_tensors='pt')))
        names, pr = self.probs(im[:2], self.banks['ROOMS'])
        pr = pr.mean(0)
        k = int(pr.argmax())
        out = {'scene_type': names[k], 'scene_confidence': float(pr[k]), 'objects': [], 'object_boxes': {},
               'hazard': 'none', 'hazard_box': None, 'survivor': False, 'survivor_box': None, 'evidence': 'clip'}
        names, pl = self.probs(im[1:2], self.banks['LABELS'])
        k = int(pl[0].argmax())
        if names[k] != 'none' and float(pl[0, k]) > 0.8:
            out['objects'] = [names[k]]
        if signs:
            names, ph = self.probs(im[2:2 + len(signs)], self.banks['HAZARDS'])
            i, k = divmod(int(ph.argmax()), ph.shape[1])
            if names[k] != 'other' and float(ph[i, k]) > 0.55:
                x1, y1, x2, y2 = signs[i]
                out['hazard'], out['hazard_box'] = names[k], [x1 / w, y1 / h, x2 / w, y2 / h]
        if faces:   # always true: face boxes + the three strips
            names, pp = self.probs(im[2 + len(signs):], self.banks['PERSON'])
            paper = pp[:, names.index('paper')]
            i = int(paper.argmax())
            if float(paper[i]) > 0.6:
                x1, y1, x2, y2 = faces[i]
                out['survivor'], out['survivor_box'] = True, [x1 / w, y1 / h, x2 / w, y2 / h]
                out['survivor_p'] = float(paper[i])
        return out


# ---------------- reporter ----------------
class Reporter:
    """Keeps the latest wanted payload per task; a worker thread sends it until the server answers."""
    def __init__(self, node):
        self.node, self.lock, self.wake = node, threading.Lock(), threading.Event()
        self.want, self.sent, self.info = {}, {}, {t: {'status': 'waiting'} for t in TASKS}
        threading.Thread(target=self.run, daemon=True).start()

    def submit(self, task_id, scene_type='', label='', pos=None, message='', why=''):
        p = {'group_id': GROUP_ID or 'group14_XXXX', 'task_id': task_id, 'task_type': TASKS[task_id],
             'scene_type': scene_type, 'label': label, 'pos': list(pos) if pos is not None else None,
             'message': message}
        err = validate(p, check_group=not DRY_RUN)
        with self.lock:
            if err:
                if self.info[task_id]['status'] == 'waiting':
                    self.info[task_id]['note'] = err
                return
            key = json.dumps({k: v for k, v in p.items() if k != 'group_id'}, sort_keys=True)
            if self.want.get(task_id, (None,))[0] == key:
                return
            self.want[task_id] = (key, p, why)
        self.wake.set()

    def run(self):
        while True:
            self.wake.wait(1.0)
            self.wake.clear()
            with self.lock:
                todo = [(t, k, p, why) for t, (k, p, why) in self.want.items()
                        if self.sent.get(t, (None, 0))[0] != k and time.time() - self.sent.get(t, (None, 0))[1] > MIN_RESEND_S]
            for tid, key, p, why in todo:
                res = {'status': 'dry-run'} if DRY_RUN else self.post(p)
                st = str(res.get('status', 'error'))
                with self.lock:
                    if st == 'error':
                        self.sent[tid] = (None, time.time())          # retry after MIN_RESEND_S
                    else:
                        self.sent[tid] = (key, time.time())           # accepted/rejected: resend only if it changes
                    self.info[tid] = {'status': st, 'payload': p, 'reply': res, 'why': why,
                                      'time': time.strftime('%H:%M:%S')}
                try:
                    with open(REPORT_LOG, 'a') as f:
                        f.write(json.dumps({'time': time.strftime('%H:%M:%S'), 'sent': p, 'reply': res}) + '\n')
                except OSError:
                    pass
                what = ' '.join(str(v) for v in (p['scene_type'], p['label'], p['pos'] if p['pos'] else '',
                                                 repr(p['message']) if p['message'] else '') if v != '')
                extra = {k: v for k, v in res.items() if k not in ('status', 'group_id', 'task_id', 'message')}
                self.node.event('REPORT', f'{tid}: {what} -> {st.upper()}' + (f' {json.dumps(extra)}' if extra else ''))

    @staticmethod
    def post(p):
        err = ''
        for attempt in range(3):
            try:
                req = urllib.request.Request(REPORT_URL, data=json.dumps(p).encode(), method='POST',
                                             headers={'Content-Type': 'application/json'})
                with urllib.request.urlopen(req, timeout=3.0) as r:
                    return json.loads(r.read().decode() or '{}')
            except urllib.error.HTTPError as e:
                try:
                    return json.loads(e.read().decode())
                except Exception:
                    return {'status': 'error', 'reason': f'HTTP {e.code}'}
            except Exception as e:
                err = str(e)
                time.sleep(0.5 * (attempt + 1))
        return {'status': 'error', 'reason': err}

    def snapshot(self):
        with self.lock:
            return json.loads(json.dumps(self.info))


# ---------------- the node ----------------
class SceneNew(Node):
    def __init__(self):
        super().__init__('scene_new', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, BAG)])
        self.lock = threading.RLock()
        self.tf_buffer = Buffer(cache_time=Duration(seconds=30))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.img_msg = self.qr_msg = self.depth_msg = None
        self.Kc = self.Kd = None
        self.cam_frame = 'camera_color_optical_frame'
        self.qr_det = cv2.QRCodeDetector()
        self.qr_det2 = cv2.QRCodeDetectorAruco() if hasattr(cv2, 'QRCodeDetectorAruco') else None
        self.face_det = cv2.CascadeClassifier(os.path.join(cv2.data.haarcascades, 'haarcascade_frontalface_default.xml'))

        # state (guarded by self.lock)
        self.cells = {}                     # arena cell -> Counter(room -> score)
        self.survivors, self.hazards, self.objects = Things('survivor'), Things('hazard'), Things('object')
        self.qrs = {}                       # text -> {'xy','n','first','last'}
        self.events = deque(maxlen=200)
        self.view = {}                      # what the camera currently shows (for overlay)
        self.last_brain = None              # (time, mode, answer, cell)
        self.queried = {}                   # (cell, heading bin) -> (wall time, thumbnail) of last brain query
        self.task_why = {}

        # loop bookkeeping
        self.last_pose = None               # (wall t, yaw) of the camera at the last analysed frame
        self.frame_no, self.n_skipped = 0, Counter()
        self.qr_t = self.survivor_seen_t = self.qr_seen_t = 0.0
        self.qr_draw = []
        self.last_query_thumb = None
        self.ros_t_last = None
        self.stats = {'loop_ms': 0.0, 'brain_ms': 0.0, 'brain_n': 0, 'brain_err': 0}

        # brain thread: gets the newest candidate view only
        self.brain_mode = 'none'
        self.brain_slot, self.brain_cv = None, threading.Condition()
        self.clip = None
        self.reporter = Reporter(self)

        # raw=True: keep the serialized bytes and deserialize only the frames we actually use (the camera
        # streams arrive at 30 Hz; deserializing every depth image in Python alone costs most of a core)
        self.create_subscription(CompressedImage, '/camera/color/image_raw/compressed', self.on_image,
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(Image, '/camera/depth/image_raw', self.on_depth, qos_profile_sensor_data, raw=True)
        # camera_info: read once, then unsubscribe (intrinsics don't change)
        self.cinfo_sub = self.create_subscription(CameraInfo, '/camera/color/camera_info', self.on_cinfo,
                                                  qos_profile_sensor_data, raw=True)
        self.dinfo_sub = self.create_subscription(CameraInfo, '/camera/depth/camera_info', self.on_dinfo,
                                                  qos_profile_sensor_data, raw=True)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.dbg_pub = self.create_publisher(Image, '/scene/debug_image', 1)
        self.dbgc_pub = self.create_publisher(CompressedImage, '/scene/debug_image/compressed', 1)
        self.marker_pub = self.create_publisher(MarkerArray, '/scene/markers', latched)
        self.status_pub = self.create_publisher(String, '/scene/status', latched)
        self.event_pub = self.create_publisher(String, '/scene/events', 20)
        self.qr_pub = self.create_publisher(String, '/scene/qr', 10)

        threading.Thread(target=self.loop, daemon=True).start()
        threading.Thread(target=self.qr_loop, daemon=True).start()
        threading.Thread(target=self.brain_loop, daemon=True).start()
        self.create_timer(1.0, self.publish_status)
        self.create_timer(2.0, self.publish_markers)
        mode = 'DRY RUN (nothing sent to the scoring server)' if DRY_RUN else f'REPORTING to {REPORT_URL} as {GROUP_ID}'
        self.event('INFO', f'scene_new up: {mode}; brain={BRAIN_MODE}; m01={M01_LABEL or "any"}, '
                           f'm03 room={M03_ROOM or "any"}; frame={ARENA_FRAME}' + (' [bag/sim time]' if BAG else ''))

    # ---------- inputs ----------
    def on_image(self, raw):
        self.img_msg = raw          # serialized CompressedImage
        self.qr_msg = raw

    def on_depth(self, raw):
        self.depth_msg = raw        # serialized Image

    def latest_depth(self):
        raw = self.depth_msg
        if raw is None:
            return None
        cache = getattr(self, '_depth_cache', (None, None))
        if cache[0] is not raw:
            cache = (raw, self.depth_m(deserialize_message(raw, Image)))
            self._depth_cache = cache
        return cache[1]

    def on_cinfo(self, raw):
        if self.Kc is not None:
            return
        m = deserialize_message(raw, CameraInfo)
        self.Kc = (m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height)
        if m.header.frame_id:
            self.cam_frame = m.header.frame_id

    def on_dinfo(self, raw):
        if self.Kd is not None:
            return
        m = deserialize_message(raw, CameraInfo)
        self.Kd = (m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height)

    # ---------- events ----------
    def event(self, kind, msg):
        e = {'t': time.strftime('%H:%M:%S'), 'kind': kind, 'msg': msg}
        with self.lock:
            self.events.append(e)
        print(f'[{e["t"]}] {kind:8s} {msg}', flush=True)
        self.event_pub.publish(String(data=json.dumps(e)))
        try:
            with open(HISTORY_LOG, 'a') as f:
                f.write(json.dumps(e) + '\n')
        except OSError:
            pass

    # ---------- geometry ----------
    def cam_tf(self, stamp):
        """(R, t) camera->arena frame at the image time (falls back to latest), or None."""
        try:
            tr = self.tf_buffer.lookup_transform(ARENA_FRAME, self.cam_frame, Time.from_msg(stamp))
        except Exception:
            try:
                tr = self.tf_buffer.lookup_transform(ARENA_FRAME, self.cam_frame, Time())
            except Exception:
                return None
        return tf_matrix(tr)

    def depth_m(self, msg):
        if msg is None:
            return None
        if msg.encoding not in ('16UC1', 'mono16', '32FC1'):
            return None
        dt = np.uint16 if msg.encoding != '32FC1' else np.float32
        a = np.frombuffer(msg.data, dtype=dt).reshape(msg.height, msg.step // np.dtype(dt).itemsize)[:, :msg.width]
        return a.astype(np.float32) / 1000.0 if dt == np.uint16 else a

    def Kcolor(self, w, h):
        if self.Kc and self.Kc[4] == w and self.Kc[5] == h:
            return self.Kc[:4]
        f = 0.72 * w
        return (f, f, w / 2, h / 2)

    def box_depth(self, depth, box, w, h):
        """Median depth (m) of the middle of a colour-pixel box. Depth is not registered to colour, so the
        box is mapped through both intrinsics (the small baseline is ignored)."""
        if depth is None:
            return None
        fx, fy, cx, cy = self.Kcolor(w, h)
        dh, dw = depth.shape
        if self.Kd and self.Kd[4] == dw and self.Kd[5] == dh:
            dfx, dfy, dcx, dcy = self.Kd[:4]
        else:
            dfx, dfy, dcx, dcy = fx * dw / w, fy * dh / h, dw / 2, dh / 2
        x1, y1, x2, y2 = box
        mx, my = (x2 - x1) / 4, (y2 - y1) / 4
        u1, u2 = [int(dcx + (u - cx) * dfx / fx) for u in (x1 + mx, x2 - mx)]
        v1, v2 = [int(dcy + (v - cy) * dfy / fy) for v in (y1 + my, y2 - my)]
        c = depth[max(v1, 0):max(min(v2, dh), 0), max(u1, 0):max(min(u2, dw), 0)]
        if c.size == 0:
            return None
        c = c[::2, ::2]
        c = c[np.isfinite(c) & (c > 0.1)]
        return float(np.median(c)) if c.size > 20 else None

    def locate(self, pose, depth, box, w, h, lo=0.15, hi=NEAR_M):
        """Arena (x, y) of what is inside a colour-pixel box, pulled back off the wall; None without TF."""
        if pose is None:
            return None
        R, t = pose
        fx, fy, cx, cy = self.Kcolor(w, h)
        d = self.box_depth(depth, box, w, h)
        d = DEFAULT_M if d is None else min(max(d, lo), hi)
        u, v = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
        p = (R @ np.array([(u - cx) / fx * d, (v - cy) / fy * d, d]) + t)[:2]
        ray = p - t[:2]
        L = float(np.hypot(*ray))
        if L > 1e-3:
            p = p - ray / L * min(PULLBACK_M, 0.5 * L)
        a = map_to_arena(float(p[0]), float(p[1]))
        if max(abs(a[0]), abs(a[1])) > ARENA_MAX_M:      # odometry/SLAM jumped: don't place anything
            if time.time() - getattr(self, '_jump_warn_t', 0) > 10.0:
                self._jump_warn_t = time.time()
                self.event('WARN', f'position {a[0]:.1f},{a[1]:.1f} is outside the arena (> {ARENA_MAX_M} m from start): '
                                   'SLAM/odometry jumped? positions ignored until it is back')
            return None
        return a

    @staticmethod
    def cam_yaw(pose):
        R, _ = pose
        z = R[:, 2]                         # optical axis in the arena frame
        return math.degrees(math.atan2(z[1], z[0]))

    # ---------- local loop ----------
    def loop(self):
        period = 1.0 / HZ
        while rclpy.ok():
            t0 = time.monotonic()
            try:
                self.analyse()
            except Exception as e:
                self.event('ERROR', f'analyse: {type(e).__name__}: {e}')
            self.stats['loop_ms'] = 0.9 * self.stats['loop_ms'] + 0.1 * (time.monotonic() - t0) * 1000
            time.sleep(max(0.05, period - (time.monotonic() - t0)))

    def check_time_jump(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.ros_t_last is not None and now < self.ros_t_last - 1.0:
            self.tf_buffer.clear()
            self.last_pose = None
            self.event('INFO', 'time jumped back (bag restarted?) - TF buffer cleared, results kept')
        self.ros_t_last = now

    def analyse(self):
        raw, self.img_msg = self.img_msg, None
        if raw is None:
            return
        msg = deserialize_message(raw, CompressedImage)
        self.check_time_jump()
        if msg.header.frame_id:
            self.cam_frame = msg.header.frame_id
        pose = self.cam_tf(msg.header.stamp)
        now = time.time()
        stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # (1) motion gate BEFORE decoding: turning fast = blurred view + wrong cell
        turn = 0.0
        if pose is not None:
            yaw = self.cam_yaw(pose)
            if self.last_pose is not None and stamp_s - self.last_pose[0] > 1e-3:
                dyaw = (yaw - self.last_pose[1] + 180) % 360 - 180
                turn = abs(dyaw) / (stamp_s - self.last_pose[0])
            self.last_pose = (stamp_s, yaw)
        if turn > TURN_MAX_DPS:
            self.n_skipped['turning'] += 1
            return
        # (2) half-size decode (cheap), full size only when it goes to the brain
        small = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_REDUCED_COLOR_2)
        if small is None:
            return
        self.frame_no += 1
        sh, sw = small.shape[:2]
        W, H = sw * 2, sh * 2
        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
        sharp = cv2.Laplacian(gray, cv2.CV_32F).var()
        depth = self.latest_depth()

        # (3) cheap cues (pixel boxes in full-resolution coordinates)
        signs = self.sign_boxes(small)
        faces = self.faces(gray) if self.frame_no % FACE_EVERY == 0 or now - self.survivor_seen_t < 5 else []
        props = self.prop_score(small, depth, W, H)
        centre = (W * 0.3, H * 0.25, W * 0.7, H * 0.75)
        cd = self.box_depth(depth, centre, W, H)
        view_xy = self.locate(pose, depth, centre, W, H, VIEW_MIN_M, VIEW_MAX_M)
        view_cell = cell_of(view_xy) if view_xy is not None else None
        heading = None if pose is None else int(((self.cam_yaw(pose) - math.degrees(START[2])) % 360) // HEADING_BIN)
        if faces:
            self.survivor_seen_t = now
        with self.lock:
            self.view = {'cell': view_cell, 'props': props, 'sharp': sharp, 'depth': cd, 'signs': signs,
                         'faces': faces, 'room': self.cell_room(view_cell)[0] if view_cell else None}

        # (4) brain candidate: a new, sharp view (or one with strong cues)
        thumb = cv2.resize(gray, (32, 24), interpolation=cv2.INTER_AREA).astype(np.int16)
        cues = props > 0.04 or bool(signs) or bool(faces)
        new_view = (self.last_query_thumb is None or np.abs(thumb - self.last_query_thumb).mean() > SAME_VIEW_DIFF)
        key = (view_cell, heading)
        qt, qthumb = self.queried.get(key, (-1e9, None))
        fresh = (now - qt > (REVISIT_S / (2 if cues else 1)) or qthumb is None
                 or np.abs(thumb - qthumb).mean() > OTHER_VIEW_DIFF)        # same cell, but a different picture
        reason = None
        if sharp < BLUR_MIN and not cues:
            self.n_skipped['blank/blurry'] += 1
        elif cd is not None and cd < 0.25 and not cues:
            self.n_skipped['too close'] += 1
        elif not new_view:
            self.n_skipped['same view'] += 1
        elif view_cell is None and pose is not None:
            self.n_skipped['no position'] += 1                 # odometry jumped: an answer couldn't be placed
        elif not fresh:
            self.n_skipped['cell seen'] += 1
        else:
            reason = 'cues' if cues else 'new view'
        if reason and self.brain_mode != 'none':
            full = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            with self.brain_cv:
                prio = (2 if cues else 1, props)
                if self.brain_slot is None or prio >= self.brain_slot['prio'] or now - self.brain_slot['t'] > 1.0:
                    self.brain_slot = {'img': full, 'stamp': stamp_s, 'pose': pose, 'depth': depth, 'key': key, 'thumb': thumb,
                                       'signs': signs, 'faces': faces, 'prio': prio, 't': now, 'reason': reason}
                    self.brain_cv.notify()

        self.draw_debug(small, signs, faces)

    def prop_score(self, small, depth, W, H):
        """Fraction of NEAR pixels that look like coloured props (not OSB, not grey board, not floor)."""
        hsv = cv2.cvtColor(cv2.resize(small, (80, 60), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2HSV)
        hh, s, v = hsv[..., 0].astype(np.int16), hsv[..., 1], hsv[..., 2]
        osb = (hh >= 8) & (hh <= 30) & (s < 170)               # tan chipboard
        colourful = (s > 90) & (v > 60) & ~osb
        if depth is not None:
            fx, fy, cx, cy = self.Kcolor(W, H)
            dh, dw = depth.shape
            dfx, dfy, dcx, dcy = self.Kd[:4] if (self.Kd and self.Kd[4] == dw) else (fx * dw / W, fy * dh / H, dw / 2, dh / 2)
            us = (dcx + ((np.arange(80) + 0.5) * W / 80 - cx) * dfx / fx).astype(int)
            vs = (dcy + ((np.arange(60) + 0.5) * H / 60 - cy) * dfy / fy).astype(int)
            ok_u, ok_v = (us >= 0) & (us < dw), (vs >= 0) & (vs < dh)
            d = np.zeros((60, 80), np.float32)
            d[np.ix_(ok_v, ok_u)] = depth[np.ix_(vs[ok_v], us[ok_u])]
            colourful &= (d > 0.1) & (d < NEAR_M)               # far = lab clutter over the walls
        return float(colourful.mean())

    @staticmethod
    def sign_boxes(small):
        """Saturated yellow triangles (hazard signs). Returns full-resolution boxes."""
        hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        m = cv2.inRange(hsv, (18, 140, 120), (34, 255, 255))
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        h, w = small.shape[:2]
        out = []
        for c in sorted(cnts, key=cv2.contourArea, reverse=True)[:6]:
            a = cv2.contourArea(c)
            if a < 80:
                break
            x, y, bw, bh = cv2.boundingRect(c)
            hull = cv2.convexHull(c)
            corners = len(cv2.approxPolyDP(hull, 0.07 * cv2.arcLength(hull, True), True))
            fill = a / float(bw * bh)
            if 0.5 < bw / bh < 2.0 and (corners == 3 or 0.35 < fill < 0.7):
                p = int(0.2 * max(bw, bh))
                out.append((2 * max(x - p, 0), 2 * max(y - p, 0), 2 * min(x + bw + p, w), 2 * min(y + bh + p, h)))
            if len(out) >= 3:
                break
        return out

    def faces(self, gray):
        fs = self.face_det.detectMultiScale(gray, scaleFactor=1.2, minNeighbors=5, minSize=(14, 14))
        out = []
        for x, y, w, h in (fs if len(fs) else []):
            # poster = face + shoulders below it: widen the box (2x full-res coordinates)
            out.append((2 * max(x - w, 0), 2 * max(y - h // 2, 0), 2 * min(x + 2 * w, gray.shape[1]),
                        2 * min(y + 4 * h, gray.shape[0])))
        return out[:3]

    # ---------- QR ----------
    def qr_loop(self):
        while rclpy.ok():
            now = time.time()
            active = now - self.survivor_seen_t < QR_ACTIVE_S or now - self.qr_seen_t < QR_ACTIVE_S
            time.sleep(1.0 / (QR_HZ_ACTIVE if active else QR_HZ))
            raw, self.qr_msg = self.qr_msg, None
            if raw is None:
                continue
            try:
                self.read_qr(deserialize_message(raw, CompressedImage))
            except Exception as e:
                self.event('ERROR', f'qr: {type(e).__name__}: {e}')

    def read_qr(self, msg):
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        if img is None:
            return
        found = []
        for det in filter(None, (self.qr_det, self.qr_det2)):
            ok, texts, pts, _ = det.detectAndDecodeMulti(img)
            if ok and pts is not None:
                self.qr_seen_t = time.time()
                found = [(t, p) for t, p in zip(texts, pts) if t]
                if found:
                    break
                for p in pts:                                  # located but unreadable: zoom + sharpen
                    x, y, bw, bh = cv2.boundingRect(p.astype(np.float32))
                    m = int(0.2 * max(bw, bh))
                    roi = img[max(y - m, 0):y + bh + m, max(x - m, 0):x + bw + m]
                    if roi.size == 0:
                        continue
                    g = cv2.resize(roi, None, fx=3, fy=3, interpolation=cv2.INTER_CUBIC)
                    g = cv2.addWeighted(g, 1.8, cv2.GaussianBlur(g, (0, 0), 3), -0.8, 0)
                    t, _, _ = self.qr_det.detectAndDecode(g)
                    if t:
                        found.append((t, p))
                if found:
                    break
        if not found:
            return
        H, W = img.shape[:2]
        pose = self.cam_tf(msg.header.stamp)
        depth = self.latest_depth()
        now = time.time()
        for text, p in found:
            x1, y1 = p.min(axis=0)
            x2, y2 = p.max(axis=0)
            xy = self.locate(pose, depth, (x1, y1, x2, y2), W, H)
            self.qr_draw = [(p / 2.0, text, now)] + [d for d in self.qr_draw if now - d[2] < 1.5][:3]
            with self.lock:
                q = self.qrs.get(text)
                if q is None:
                    q = self.qrs[text] = {'pts': [], 'n': 0, 'first': now}
                    self.event('QR', f'"{text}" at {cell_of(xy) if xy else "?"}'
                                     + (f' (cue: {cue_scene(text)})' if cue_scene(text) else ''))
                    self.qr_pub.publish(String(data=text))
                if xy is not None:
                    q['pts'] = (q['pts'] + [xy])[-20:]
                q['n'] += 1
                q['last'] = now
                self.update_tasks()

    # ---------- brain ----------
    def choose_brain(self):
        if BRAIN_MODE == 'none':
            return 'none'
        if BRAIN_MODE in ('vlm', 'auto') and GROUP_RE.fullmatch(GROUP_ID) and vlm_health():
            return 'vlm'
        if BRAIN_MODE == 'vlm':
            return 'vlm'                                       # forced: keep trying
        if BRAIN_MODE == 'clip' or BAG:
            return 'clip'                                      # local CLIP only when asked, or replaying a bag
        return 'none'                                          # on the robot: never load PyTorch next to Nav2/SLAM

    def brain_loop(self):
        checked, backoff = 0.0, 2.5
        while rclpy.ok():
            if time.time() - checked > 30.0:
                mode = self.choose_brain()
                checked = time.time()
                if mode != self.brain_mode:
                    why = '' if mode == 'vlm' else (' (no valid --group)' if not GROUP_RE.fullmatch(GROUP_ID)
                                                     else f' ({VLM_URL} unreachable)')
                    if mode == 'none':
                        why += ' - QR/cues only, VLM re-checked every 30 s'
                    self.event('INFO', f'brain: {mode}{why}')
                    self.brain_mode = mode
            if self.brain_mode == 'none':
                time.sleep(1.0)
                continue
            with self.brain_cv:
                if self.brain_slot is None:
                    self.brain_cv.wait(1.0)
                job, self.brain_slot = self.brain_slot, None
            if job is None:
                continue
            mode = self.brain_mode
            t0 = time.monotonic()
            try:
                if mode == 'vlm':
                    img = job['img']
                    ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])
                    ans = vlm_ask(jpg.tobytes())
                else:
                    if self.clip is None:
                        self.event('INFO', 'loading local CLIP fallback (first use)...')
                        self.clip = ClipBrain()
                        self.event('INFO', 'CLIP ready')
                    ans = self.clip.ask(job['img'], job['signs'], job['faces'])
            except Exception as e:
                self.stats['brain_err'] += 1
                msg = str(e)
                if '429' in msg:                               # rate limited: back off (honour retry-after)
                    m = re.search(r'retry-after (\d+(?:\.\d+)?)', msg)
                    backoff = float(m.group(1)) if m else min(30.0, max(5.0, 2 * backoff))
                    self.event('WARN', f'VLM rate limit (HTTP 429): pausing queries {backoff:.0f} s')
                    time.sleep(backoff)
                    continue
                self.event('WARN', f'{mode} query failed: {msg}')
                if mode == 'vlm' and BRAIN_MODE == 'auto':
                    checked = 0.0                              # re-check health
                time.sleep(2.0)
                continue
            backoff = 2.5
            dt = time.monotonic() - t0
            self.stats['brain_ms'] = 1000 * dt if self.stats['brain_n'] == 0 else 0.8 * self.stats['brain_ms'] + 200 * dt
            self.stats['brain_n'] += 1
            self.last_query_thumb = job['thumb']
            self.queried[job['key']] = (time.time(), job['thumb'])
            try:
                self.digest(job, ans, mode)
            except Exception as e:
                self.event('ERROR', f'digest: {type(e).__name__}: {e} in {str(ans)[:120]}')
            time.sleep(max(0.0, (VLM_MIN_GAP_S if mode == 'vlm' else CLIP_MIN_GAP_S) - dt))

    def digest(self, job, ans, mode):
        """Turn one brain answer into votes and sightings."""
        img, pose, depth = job['img'], job['pose'], job['depth']
        H, W = img.shape[:2]
        wgt = VLM_WEIGHT if mode == 'vlm' else CLIP_WEIGHT
        room = str(ans.get('scene_type', 'none')).strip().lower().replace(' ', '_')
        room = room if room in SCENE_TYPES else 'none'
        try:
            conf = max(0.0, min(1.0, float(ans.get('scene_confidence', 0.5))))
        except (TypeError, ValueError):
            conf = 0.5
        now = time.time()
        cell = job['key'][0]
        if VERBOSE:
            self.event('BRAIN', f'{mode} {job["reason"]} t={job["stamp"]:.1f} cell={cell}: {json.dumps(ans)[:300]}')
        with self.lock:
            self.last_brain = (now, mode, ans, cell)
            if cell is not None:
                c = self.cells.setdefault(cell, Counter())
                before = self.cell_room(cell)[0]
                c[room] += wgt * conf * (0.5 if room == 'none' else 1.0)   # 'none' votes are weaker
                after = self.cell_room(cell)[0]
                if after != before and after:
                    self.event('ROOM', f'cell {list(cell)} = {after} ({mode}, {dict(c.most_common(3))})')
            # objects
            boxes = ans.get('object_boxes') or {}
            for lb in ans.get('objects') or []:
                lb = str(lb).strip().lower().replace(' ', '_')
                if lb not in OBJECT_LABELS:
                    continue
                b = norm_box(boxes.get(lb), W, H) if isinstance(boxes, dict) else None
                xy = self.locate(pose, depth, b or (W * .3, H * .3, W * .7, H * .7), W, H)
                if xy is None:      # no TF yet: nothing to place
                    continue
                t = self.objects.add(lb, xy, wgt, now, room)
                if t.n == CONFIRM_N[mode]:
                    self.event('OBJECT', f'{lb} #{t.id} at {list(t.cell()) if t.cell() else "?"} (room {room})')
            # hazard sign
            hz = str(ans.get('hazard', 'none')).strip().lower().replace(' ', '_')
            if hz in HAZARD_LABELS and pose is not None:
                b = norm_box(ans.get('hazard_box'), W, H) or (job['signs'][0] if job['signs'] else None)
                xy = self.locate(pose, depth, b or (W * .3, H * .3, W * .7, H * .7), W, H)
                t = self.hazards.add(hz, xy, wgt, now, room) if xy is not None else None
                if t is not None and t.n == CONFIRM_N[mode]:
                    self.event('HAZARD', f'{hz} #{t.id} at {list(t.cell()) if t.cell() else "?"} (room {room})')
            # survivor poster
            if ans.get('survivor') in (True, 'true', 'yes', 1) and pose is not None:
                b = norm_box(ans.get('survivor_box'), W, H) or (job['faces'][0] if job['faces'] else None)
                xy = self.locate(pose, depth, b or (W * .3, H * .2, W * .7, H * .8), W, H)
                t = self.survivors.add('survivor', xy, float(ans.get('survivor_p', wgt)), now, room) if xy is not None else None
                self.survivor_seen_t = now
                if t is not None and (t.n == CONFIRM_N[mode] or (t.n == 1 and t.score >= CONFIRM_SCORE)):
                    self.event('SURVIVOR', f'survivor #{t.id} at {list(t.cell()) if t.cell() else "?"} (room {room})')
            found = bool(ans.get('objects')) or hz in HAZARD_LABELS or ans.get('survivor') in (True, 'true', 'yes', 1)
            if found and mode != 'vlm':
                self.queried[job['key']] = (now - REVISIT_S + 3.0, None)   # look again soon to confirm it
            self.update_tasks()

    # ---------- reasoning ----------
    def cell_room(self, cell):
        """(room, score) of an arena cell if confirmed, else (None, 0)."""
        c = self.cells.get(cell)
        if not c:
            return None, 0.0
        top = c.most_common(2)
        r, s = top[0]
        s2 = top[1][1] if len(top) > 1 else 0.0
        if r != 'none' and s >= ROOM_ENTER and s - s2 >= ROOM_MARGIN:
            return r, s
        return None, s

    def room_of(self, thing):
        cell = thing.cell()
        if cell is not None:
            r, _ = self.cell_room(cell)
            if r:
                return r, 'cell vote'
        if thing.rooms:
            return thing.rooms.most_common(1)[0][0], 'seen with'
        if thing.kind == 'object' and thing.label in LABEL_ROOM_HINT:
            return LABEL_ROOM_HINT[thing.label], 'label hint'
        return None, ''

    def confirmed(self, things):
        need = CONFIRM_N.get(self.brain_mode, 2)
        return [t for t in things.items if (t.n >= need or t.score >= CONFIRM_SCORE) and t.cell() is not None]

    def qr_near(self, thing):
        tc = thing.xy()
        best, bd = None, QR_PAIR_M
        for text, q in self.qrs.items():
            if q['pts'] and tc is not None:
                qc = np.median(np.array(q['pts']), axis=0)
                d = math.hypot(qc[0] - tc[0], qc[1] - tc[1])
                if d < bd:
                    best, bd = text, d
        return best

    def update_tasks(self):
        rp = self.reporter
        # M01 object
        objs = [t for t in self.confirmed(self.objects) if not M01_LABEL or t.label == M01_LABEL]
        if objs:
            t = max(objs, key=lambda t: t.score)
            r, src = self.room_of(t)
            rp.submit('M01', r or '', t.label, t.cell(), why=f'{t.label} #{t.id} seen {t.n}x, room by {src}')
        # M02 hazard
        hz = self.confirmed(self.hazards)
        if hz:
            t = max(hz, key=lambda t: t.score)
            r, src = self.room_of(t)
            rp.submit('M02', r or '', t.label, t.cell(), why=f'{t.label} #{t.id} seen {t.n}x, room by {src}')
        # survivors: M03 (room given in the mission) and M05 (room from the QR cue)
        sv = self.confirmed(self.survivors)
        for t in sv:
            t.qr = self.qr_near(t)
        m03 = None
        if sv:
            in_room = [t for t in sv if M03_ROOM and self.room_of(t)[0] == M03_ROOM]
            with_qr = [t for t in sv if t.qr]
            m03 = max(in_room, key=lambda t: t.score) if in_room else (with_qr[0] if with_qr else sv[0])
            r, src = self.room_of(m03)
            rp.submit('M03', r or '', '', m03.cell(),
                      why=f'survivor #{m03.id}' + (' in mission room' if in_room else ' (mission room not seen yet)'))
        # M04 QR: the M03 survivor's QR, else the first one read
        qr_text = (m03.qr if m03 is not None and m03.qr else
                   (min(self.qrs, key=lambda k: self.qrs[k]['first']) if self.qrs else None))
        cue = None
        if qr_text:
            q = self.qrs[qr_text]
            qcell = cell_of(np.median(np.array(q['pts']), axis=0)) if q['pts'] else None
            qroom = self.cell_room(qcell)[0] if qcell else None
            rp.submit('M04', qroom or (self.room_of(m03)[0] if m03 is not None else '') or '', '', None, qr_text,
                      why='QR of the M03 survivor' if m03 is not None and m03.qr == qr_text else 'first QR read')
            cue = cue_scene(qr_text)
        # M05: another survivor, preferably in the room named by the QR
        others = [t for t in sv if t is not m03]
        if others:
            cued = [t for t in others if cue and self.room_of(t)[0] == cue]
            t = max(cued, key=lambda t: t.score) if cued else max(others, key=lambda t: t.score)
            r, _ = self.room_of(t)
            rp.submit('M05', r or '', '', t.cell(),
                      why=f'survivor #{t.id}' + (f' in cued room {cue}' if cued else (f' (cue {cue} not matched)' if cue else '')))

    # ---------- outputs ----------
    def draw_debug(self, small, signs, faces):
        if self.dbg_pub.get_subscription_count() == 0 and self.dbgc_pub.get_subscription_count() == 0:
            return
        img = cv2.resize(small, (480, 360))
        k = 480 / (small.shape[1] * 2)
        F = cv2.FONT_HERSHEY_SIMPLEX
        for x1, y1, x2, y2 in signs:
            cv2.rectangle(img, (int(x1 * k), int(y1 * k)), (int(x2 * k), int(y2 * k)), (0, 220, 255), 2)
        for x1, y1, x2, y2 in faces:
            cv2.rectangle(img, (int(x1 * k), int(y1 * k)), (int(x2 * k), int(y2 * k)), (0, 255, 0), 2)
        now = time.time()
        for pts, text, t in self.qr_draw:
            if now - t < 1.5:
                p = (pts * 2 * k).astype(np.int32)
                cv2.polylines(img, [p], True, (255, 0, 255), 2)
                cv2.putText(img, text[:40], tuple(p[0]), F, 0.45, (255, 0, 255), 2)
        with self.lock:
            v, lb = dict(self.view), self.last_brain
            info = self.reporter.snapshot()
        cell = v.get('cell')
        room = v.get('room') or '?'
        top = f'cell {list(cell) if cell else "?"}  room: {room}'
        cv2.rectangle(img, (0, 0), (480, 44), (0, 0, 0), -1)
        cv2.putText(img, top, (5, 18), F, 0.55, (255, 255, 255), 1)
        if lb and now - lb[0] < 8:
            a = lb[2]
            try:
                cf = f'{float(a.get("scene_confidence")):.2f}'
            except (TypeError, ValueError):
                cf = ''
            s = f'{lb[1]}: {a.get("scene_type")} {cf}'
            if a.get('survivor') in (True, 'true'):
                s += ' SURVIVOR'
            if str(a.get('hazard', 'none')) not in ('none', 'None', ''):
                s += f' hazard={a.get("hazard")}'
            if a.get('objects'):
                s += ' ' + ','.join(map(str, a['objects']))
            cv2.putText(img, s[:70], (5, 38), F, 0.45, (0, 255, 255), 1)
        else:
            cv2.putText(img, f'props {v.get("props", 0):.2f}  sharp {v.get("sharp", 0):.0f}  brain {self.brain_mode}',
                        (5, 38), F, 0.45, (180, 180, 180), 1)
        cv2.rectangle(img, (0, 360 - 16 * len(TASKS) - 4), (480, 360), (0, 0, 0), -1)
        for i, tid in enumerate(TASKS):
            d = info.get(tid, {})
            p = d.get('payload') or {}
            st = d.get('status', 'waiting')
            col = {'accepted': (0, 255, 0), 'dry-run': (0, 200, 255), 'rejected': (0, 0, 255)}.get(st, (160, 160, 160))
            body = ' '.join(str(x) for x in (p.get('scene_type'), p.get('label'), p.get('pos') or '',
                                              repr(p['message'])[:30] if p.get('message') else '') if x)
            cv2.putText(img, f'{tid} {st[:8]:8s} {body}'[:70], (5, 360 - 16 * (len(TASKS) - i) + 8), F, 0.42, col, 1)
        if self.dbg_pub.get_subscription_count():
            m = Image(height=360, width=480, encoding='bgr8', step=480 * 3, data=img.tobytes())
            m.header.frame_id = self.cam_frame
            self.dbg_pub.publish(m)
        if self.dbgc_pub.get_subscription_count():
            ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
            m = CompressedImage(format='jpeg', data=jpg.tobytes())
            m.header.frame_id = self.cam_frame
            self.dbgc_pub.publish(m)

    def publish_markers(self):
        ma = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        yaw = START[2]
        qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)

        def mk(ns, mid, typ, ax, ay, z, sx, sy, sz, rgba, text=''):
            m = Marker()
            m.header.frame_id, m.header.stamp = ARENA_FRAME, stamp
            m.ns, m.id, m.type, m.action = ns, mid, typ, Marker.ADD
            x, y = arena_to_map(ax, ay)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
            m.pose.orientation.z, m.pose.orientation.w = qz, qw
            m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), float(sz)
            m.color.r, m.color.g, m.color.b, m.color.a = (float(c) for c in rgba)
            m.text = text
            ma.markers.append(m)
            return m

        clear = Marker()
        clear.action = Marker.DELETEALL
        ma.markers.append(clear)
        with self.lock:
            cells = {c: self.cell_room(c) for c in self.cells}
            raw = {c: dict(v.most_common(2)) for c, v in self.cells.items()}
            groups = [(n, list(g.items)) for n, g in (('survivor', self.survivors), ('hazard', self.hazards),
                                                      ('object', self.objects))]
            qrs = {k: dict(v) for k, v in self.qrs.items()}
            vcell = self.view.get('cell')
            info = self.reporter.snapshot()
            need = CONFIRM_N.get(self.brain_mode, 2)
            conf_ids = {id(t) for _, items in groups for t in items if t.n >= need or t.score >= CONFIRM_SCORE}
            rooms = {id(t): self.room_of(t)[0] for _, items in groups for t in items}
        i = 0
        for c, (r, s) in cells.items():
            i += 1
            col = ROOM_COLORS.get(r or 'none')
            mk('cells', i, Marker.CUBE, c[0], c[1], 0.01, 0.98, 0.98, 0.02, (*col, 0.45 if r else 0.12))
            best = ', '.join(f'{k} {v:.1f}' for k, v in raw[c].items())
            mk('cell_text', i, Marker.TEXT_VIEW_FACING, c[0], c[1], 0.35, 0, 0, 0.16,
               (1, 1, 1, 1) if r else (0.7, 0.7, 0.7, 0.8), (r.upper() if r else '') + f'\n{best}')
        if vcell:
            mk('view', 0, Marker.CUBE, vcell[0], vcell[1], 0.02, 1.0, 1.0, 0.01, (1, 1, 0, 0.25))
        # arena grid around everything seen
        allc = list(cells) + ([vcell] if vcell else []) + [(0.0, 0.0)]
        xs, ys = [c[0] for c in allc], [c[1] for c in allc]
        x0, x1 = min(xs) - 1.5 * CELL, max(xs) + 1.5 * CELL
        y0, y1 = min(ys) - 1.5 * CELL, max(ys) + 1.5 * CELL
        g = mk('grid', 0, Marker.LINE_LIST, 0, 0, 0, 0.01, 0, 0, (0.6, 0.6, 0.6, 0.6))
        g.pose.position.x, g.pose.position.y = 0.0, 0.0
        g.pose.orientation.z, g.pose.orientation.w = 0.0, 1.0
        k = math.floor(x0 / CELL - 0.5)
        while (k + 0.5) * CELL <= x1:
            for a, b in (((k + 0.5) * CELL, y0), ((k + 0.5) * CELL, y1)):
                mx, my = arena_to_map(a, b)
                g.points.append(Point(x=float(mx), y=float(my), z=0.0))
            k += 1
        k = math.floor(y0 / CELL - 0.5)
        while (k + 0.5) * CELL <= y1:
            for a, b in ((x0, (k + 0.5) * CELL), (x1, (k + 0.5) * CELL)):
                mx, my = arena_to_map(a, b)
                g.points.append(Point(x=float(mx), y=float(my), z=0.0))
            k += 1
        mk('start', 0, Marker.TEXT_VIEW_FACING, 0, 0, 0.1, 0, 0, 0.15, (0.4, 1, 0.4, 1), 'START (0,0)')
        # things
        style = {'survivor': (Marker.CYLINDER, (0.1, 1.0, 0.1)), 'hazard': (Marker.CUBE, (1.0, 0.85, 0.0)),
                 'object': (Marker.SPHERE, (0.2, 0.5, 1.0))}
        tasks_of = {}
        for tid, d in info.items():
            p = d.get('payload')
            if p and p.get('pos'):
                tasks_of.setdefault((p['task_type'], tuple(p['pos'])), []).append(tid)
        for name, items in groups:
            typ, col = style[name]
            for t in items:
                xy = t.xy()
                if xy is None:
                    continue
                ok = id(t) in conf_ids
                i += 1
                mk(name, i, typ, xy[0], xy[1], 0.25, 0.2, 0.2, 0.5 if name == 'survivor' else 0.2, (*col, 1.0 if ok else 0.35))
                c = t.cell()
                tids = tasks_of.get((name, tuple(c)), []) if c else []
                txt = f'{t.label if name != "survivor" else "SURVIVOR"} #{t.id} x{t.n}\n{rooms.get(id(t)) or "?"} {list(c)}'
                if tids:
                    txt += '\n' + ' '.join(tids)
                if t.qr:
                    txt += f'\nQR: {t.qr[:40]}'
                mk(name + '_text', i, Marker.TEXT_VIEW_FACING, xy[0], xy[1], 0.75, 0, 0, 0.13, (*col, 1.0), txt)
        for text, q in qrs.items():
            if q['pts']:
                i += 1
                qc = np.median(np.array(q['pts']), axis=0)
                mk('qr', i, Marker.CUBE, qc[0], qc[1], 0.4, 0.12, 0.12, 0.12, (1, 0, 1, 1))
                mk('qr_text', i, Marker.TEXT_VIEW_FACING, qc[0], qc[1], 1.0, 0, 0, 0.12, (1, 0.4, 1, 1), f'QR: {text[:50]}')
        self.marker_pub.publish(ma)

    def publish_status(self):
        for name, have in (('cinfo_sub', self.Kc), ('dinfo_sub', self.Kd)):
            if have is not None and getattr(self, name, None) is not None:
                self.destroy_subscription(getattr(self, name))
                setattr(self, name, None)
        with self.lock:
            st = {
                'time': time.strftime('%H:%M:%S'), 'dry_run': DRY_RUN, 'group': GROUP_ID, 'brain': self.brain_mode,
                'tasks': self.reporter.snapshot(),
                'cells': {f'{c[0]:.2f},{c[1]:.2f}': {'room': self.cell_room(c)[0],
                                                       'votes': {k: round(v, 2) for k, v in self.cells[c].most_common(3)}}
                          for c in self.cells},
                'survivors': [{'id': t.id, 'cell': t.cell(), 'n': t.n, 'room': self.room_of(t)[0], 'qr': t.qr}
                              for t in self.survivors.items],
                'hazards': [{'id': t.id, 'label': t.label, 'cell': t.cell(), 'n': t.n, 'room': self.room_of(t)[0]}
                            for t in self.hazards.items],
                'objects': [{'id': t.id, 'label': t.label, 'cell': t.cell(), 'n': t.n, 'room': self.room_of(t)[0]}
                            for t in self.objects.items],
                'qr': {k: {'n': v['n'], 'cell': cell_of(np.median(np.array(v['pts']), axis=0)) if v['pts'] else None,
                           'cue': cue_scene(k)} for k, v in self.qrs.items()},
                'events': list(self.events)[-40:],
                'stats': {'loop_ms': round(self.stats['loop_ms'], 1), 'brain_ms': round(self.stats['brain_ms']),
                          'brain_n': self.stats['brain_n'], 'brain_err': self.stats['brain_err'],
                          'frames': self.frame_no, 'skipped': dict(self.n_skipped)},
            }
        if rclpy.ok():
            self.status_pub.publish(String(data=json.dumps(st)))


# ---------------- history viewer (another terminal / the laptop) ----------------
RVIZ_CFG = """Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Displays:
    - Class: rviz_default_plugins/Grid
      Name: Grid
      Enabled: true
      Cell Size: 1.0
    - Class: rviz_default_plugins/Map
      Name: Map
      Enabled: true
      Topic:
        Value: /map
        Durability Policy: Transient Local
    - Class: rviz_default_plugins/TF
      Name: TF
      Enabled: false
    - Class: rviz_default_plugins/MarkerArray
      Name: Scene
      Enabled: true
      Topic:
        Value: /scene/markers
        Durability Policy: Transient Local
    - Class: rviz_default_plugins/Image
      Name: Scene camera
      Enabled: true
      Topic:
        Value: /scene/debug_image
      Transport Hint: compressed
  Global Options:
    Fixed Frame: map
  Tools:
    - Class: rviz_default_plugins/MoveCamera
  Views:
    Current:
      Class: rviz_default_plugins/TopDownOrtho
      Scale: 120
      X: 1.5
      Y: 1.0
Window Geometry:
  Width: 1400
  Height: 900
"""


class Viewer(Node):
    def __init__(self):
        super().__init__('scene_new_viewer')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/scene/status', self.on_status, latched)
        self.last = time.time()
        self.create_timer(3.0, self.check)
        print('waiting for /scene/status ...', flush=True)

    def check(self):
        if time.time() - self.last > 5.0:
            print(f'\r(no status for {time.time() - self.last:.0f} s - is scene_new.py running on this ROS domain?)',
                  end='', flush=True)

    def on_status(self, m):
        self.last = time.time()
        s = json.loads(m.data)
        out = ['\033[2J\033[H']
        mode = 'DRY RUN' if s['dry_run'] else f'REPORTING as {s["group"]}'
        st = s['stats']
        out.append(f'scene_new  {s["time"]}  {mode}  brain={s["brain"]}  loop {st["loop_ms"]} ms  '
                   f'brain {st["brain_ms"]} ms x{st["brain_n"]} (err {st["brain_err"]})  frames {st["frames"]}')
        out.append('skipped: ' + ', '.join(f'{k} {v}' for k, v in st['skipped'].items()))
        out.append('')
        out.append('TASK  STATUS     SCENE_TYPE     LABEL         POS            MESSAGE / WHY')
        for tid in TASKS:
            d = s['tasks'].get(tid, {})
            p = d.get('payload') or {}
            pos = p.get('pos')
            out.append(f'{tid}   {d.get("status", "waiting")[:9]:10s} {p.get("scene_type", "") or "-":14s} '
                       f'{p.get("label", "") or "-":13s} {str(pos) if pos else "-":14s} '
                       f'{(repr(p["message"]) if p.get("message") else d.get("why") or d.get("note") or "")[:60]}')
            rep = d.get('reply')
            if rep and d.get('status') not in ('dry-run',):
                extra = {k: v for k, v in rep.items() if k not in ('group_id', 'task_id')}
                out.append(f'        server ({d.get("time")}): {json.dumps(extra)[:110]}')
        out.append('')
        cells = s['cells']
        out.append('ROOMS PER CELL: ' + ('  '.join(f'[{k}] {v["room"] or "?"}({",".join(f"{a}:{b}" for a, b in v["votes"].items())})'
                                                  for k, v in cells.items() if v['room']) or '-'))
        out.append('SURVIVORS: ' + ('  '.join(f'#{x["id"]} {x["cell"]} {x["room"] or "?"} x{x["n"]}' + (f' qr' if x['qr'] else '')
                                             for x in s['survivors']) or '-'))
        out.append('HAZARDS:   ' + ('  '.join(f'{x["label"]} {x["cell"]} {x["room"] or "?"} x{x["n"]}' for x in s['hazards']) or '-'))
        out.append('OBJECTS:   ' + ('  '.join(f'{x["label"]} {x["cell"]} {x["room"] or "?"} x{x["n"]}' for x in s['objects']) or '-'))
        out.append('QR:        ' + ('  '.join(f'"{k}" {v["cell"]}' + (f' cue={v["cue"]}' if v['cue'] else '')
                                             for k, v in s['qr'].items()) or '-'))
        out.append('')
        out.append('HISTORY (newest last):')
        for e in s['events'][-22:]:
            out.append(f'  {e["t"]} {e["kind"]:8s} {e["msg"][:150]}')
        print('\n'.join(out), flush=True)


def main():
    import signal
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))   # kill -> clean summary
    rclpy.init()
    if _flag('viewer'):
        rv = None
        if _flag('rviz'):
            path = '/tmp/scene_new.rviz'
            with open(path, 'w') as f:
                f.write(RVIZ_CFG)
            rv = subprocess.Popen(['rviz2', '-d', path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        node = Viewer()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            if rv:
                rv.terminate()
        return
    node = SceneNew()
    ex = SingleThreadedExecutor()     # callbacks only store data; the work runs in the node's own threads
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        print('\nfinal task state:')
        for tid, d in node.reporter.snapshot().items():
            p = d.get('payload') or {}
            print(f'  {tid} {d.get("status")}: {json.dumps({k: v for k, v in p.items() if k != "group_id"})}')


if __name__ == '__main__':
    main()
