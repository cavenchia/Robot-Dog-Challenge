"""mock_ai_server: stand-ins for the course's two servers, to test the dog's scene pipeline
without RI_network (or before the real ones answer).

  VLM gateway   :8000  GET /health, POST <any path> multipart (group_id, prompt, image)
                       -> {"success", "group_id", "request_id", "result", "processing_time_s"}
  task report   :8001  POST /task_report (booklet v5 JSON), GET /results (what it got)

Behaves like the real ones where the booklet / Lab 6 say how: images over 1024x768 -> HTTP 413
image_dimensions_exceeded, one query per group at a time (a second one -> HTTP 429), answers in
delay_min..delay_max s (3-5 s, the lab measured ~3-4 s). The task-report side checks the
fixed vocabularies and the group##_XXXX id and replies accepted / rejected like the booklet; like
the server's practice mode it also says true/false per evaluated field, against the booklet's
example missions (clinic/medical_kit, kitchen/high_voltage, kitchen survivor, market survivor,
"My friend is in the market."). The real practice mode's exact reply fields are not published.

The VLM answers are made up but plausible: a curtain question gets "yes", a QR question the
booklet's QR text, anything else the next scene from a fixed cycle as the JSON the dog's prompt
asks for (scene.py PROMPT). --answers FILE replaces the cycle (a JSON list of results).

  ros2 run lite3_obstacle_crossing mock_ai_server                # both, on 0.0.0.0
  python3 -m lite3_obstacle_crossing.mock_ai_server --delay 0.2  # no ROS needed
"""

import argparse
import json
import random
import re
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# + the rules of 2026-11-24 (Agnes's scene_new3+): 8 scene types, medical_equipment
SCENE_TYPES = ('kitchen', 'market', 'workshop', 'clinic', 'cleaning_room', 'clothes_shop',
               'fitness_centre', 'furniture_shop')
LABELS = ('medical_kit', 'medical_equipment', 'hand_tools', 'food', 'water', 'utensils',
          'high_voltage', 'radioactive', 'chemical', 'biological', 'flammable')
TASK_TYPES = {'M01': 'object', 'M02': 'hazard', 'M03': 'survivor', 'M04': 'qr',
              'M05': 'survivor'}
# booklet v5 example missions (the practice server is set to "the missions in the booklet")
KEY = {
    'M01': dict(scene_type='clinic', label='medical_kit', pos=[3.06, 2.04]),
    'M02': dict(scene_type='kitchen', label='high_voltage', pos=[4.08, 2.04]),
    'M03': dict(scene_type='kitchen', pos=[2.04, 3.06]),
    'M04': dict(message='My friend is in the market.'),
    'M05': dict(scene_type='market', pos=[3.06, 3.06]),
}
EVALUATED = {'object': ('label', 'scene_type', 'pos'), 'hazard': ('label', 'scene_type', 'pos'),
             'survivor': ('scene_type', 'pos'), 'qr': ('message',)}

SCENES = [
    {'scene_type': 'clinic', 'objects': ['medical_kit'], 'hazards': [], 'survivor': False,
     'qr_text': '', 'confidence': 0.9},
    {'scene_type': 'kitchen', 'objects': ['utensils'], 'hazards': ['high_voltage'],
     'survivor': False, 'qr_text': '', 'confidence': 0.85},
    {'scene_type': 'kitchen', 'objects': ['food'], 'hazards': [], 'survivor': True,
     'qr_text': '', 'confidence': 0.8},
    {'scene_type': 'market', 'objects': ['food', 'water'], 'hazards': [], 'survivor': True,
     'qr_text': '', 'confidence': 0.8},
    {'scene_type': 'workshop', 'objects': ['hand_tools'], 'hazards': ['flammable'],
     'survivor': False, 'qr_text': '', 'confidence': 0.75},
    {'scene_type': 'none', 'objects': [], 'hazards': [], 'survivor': False, 'qr_text': '',
     'confidence': 0.6},
]


def agnes_answer(a):
    """A cycle answer in the keys scene_agnes's VLM prompt asks for."""
    objs = ['medical_equipment' if o == 'medical_kit' else o for o in a.get('objects') or []]
    hz = (a.get('hazards') or ['none'])[0]
    surv = bool(a.get('survivor'))
    return {'scene_type': a.get('scene_type', 'none'),
            'scene_confidence': a.get('confidence', 0.7), 'objects': objs,
            'object_boxes': {o: [0.3, 0.5, 0.5, 0.8] for o in objs}, 'hazard': hz,
            'hazard_box': [0.6, 0.3, 0.7, 0.45] if hz != 'none' else None,
            'hazard_symbol': 'lightning bolt' if hz == 'high_voltage' else '',
            'survivor': surv, 'survivor_box': [0.4, 0.2, 0.6, 0.7] if surv else None,
            'survivor_qr': None, 'evidence': 'mock'}


def jpeg_size(data):
    i = 2
    while i + 9 < len(data):
        if data[i] != 0xFF:
            return None
        m = data[i + 1]
        if m in (0xC0, 0xC1, 0xC2):
            return (data[i + 7] << 8) + data[i + 8], (data[i + 5] << 8) + data[i + 6]
        i += 2 + (data[i + 2] << 8) + data[i + 3]
    return None


def parse_multipart(body, ctype):
    """{name: bytes} from a multipart/form-data body."""
    m = re.search(r'boundary="?([^";]+)"?', ctype or '')
    if not m:
        return {}
    out = {}
    for part in body.split(b'--' + m.group(1).encode()):
        if b'\r\n\r\n' not in part:
            continue
        head, data = part.split(b'\r\n\r\n', 1)
        n = re.search(rb'name="([^"]+)"', head)
        if n:
            out[n.group(1).decode()] = data[:-2] if data.endswith(b'\r\n') else data
    return out


class State:
    def __init__(self, args):
        self.args = args
        self.busy = set()
        self.lock = threading.Lock()
        self.n = 0
        self.answers = SCENES
        if args.answers:
            with open(args.answers) as f:
                self.answers = json.load(f)
        self.results = {}
        self.log = []


def check_report(r):
    """(None, evaluation) if valid, else (reason, None). booklet v5 pages 9-11."""
    if not isinstance(r, dict):
        return 'Invalid JSON', None
    gid = str(r.get('group_id', ''))
    if not re.fullmatch(r'group\d{2}_[A-Za-z0-9]{4}', gid):
        return 'Invalid group_id', None
    tid = r.get('task_id')
    if tid not in TASK_TYPES:
        return 'Invalid task_id', None
    tt = r.get('task_type')
    if tt not in EVALUATED:
        return 'Invalid task_type', None
    if tt != TASK_TYPES[tid]:
        return 'task_type does not match task_id', None
    if r.get('scene_type', '') not in SCENE_TYPES + ('',):
        return 'Invalid scene_type', None
    if r.get('label', '') not in LABELS + ('',):
        return 'Invalid label', None
    pos = r.get('pos')
    if pos is not None and not (isinstance(pos, list) and len(pos) == 2 and
                                all(isinstance(v, (int, float)) for v in pos)):
        return 'Invalid pos', None
    if not isinstance(r.get('message', ''), str):
        return 'Invalid message', None
    key = KEY[tid]
    ev = {}
    for f in EVALUATED[tt]:
        if f == 'pos':
            ok = pos is not None and all(abs(a - b) <= 0.5 for a, b in zip(pos, key['pos']))
            ev[f] = bool(ok and all(ev.get(g, True) for g in ('label', 'scene_type')))
        elif f == 'message':
            ev[f] = r.get('message', '').strip().lower() == key['message'].lower()
        else:
            ev[f] = r.get(f, '') == key[f]
    return None, ev


def make_handler(state, kind):
    class H(BaseHTTPRequestHandler):
        server_version = 'mock-ai/1'

        def log_message(self, fmt, *a):
            pass

        def send(self, code, obj):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def say(self, line):
            line = time.strftime('%H:%M:%S ') + f'[{kind}] ' + line
            print(line, flush=True)
            state.log.append(line)

        def do_GET(self):
            if kind == 'vlm' and self.path.startswith('/health'):
                return self.send(200, {'status': 'ok', 'openai_configured': True,
                                       'model': 'mock'})
            if kind == 'score' and self.path.startswith('/results'):
                return self.send(200, state.results)
            if kind == 'score' and self.path.startswith('/health'):
                return self.send(200, {'status': 'ok', 'mode': 'practice (mock)'})
            self.send(404, {'detail': 'Not Found'})

        def do_POST(self):
            n = int(self.headers.get('Content-Length') or 0)
            body = self.rfile.read(n)
            if kind == 'score':
                return self.task_report(body)
            return self.query(body)

        def task_report(self, body):
            if not self.path.startswith('/task_report'):
                return self.send(404, {'detail': 'Not Found'})
            try:
                r = json.loads(body.decode() or '{}')
            except ValueError:
                r = None
            reason, ev = check_report(r)
            gid = str((r or {}).get('group_id', '')).split('_')[0]
            tid = (r or {}).get('task_id')
            if reason:
                self.say(f'REJECTED {tid}: {reason} | {body[:200]!r}')
                return self.send(400, {'status': 'rejected', 'group_id': gid, 'task_id': tid,
                                       'reason': reason})
            state.results[tid] = dict(r, evaluation=ev, t=time.strftime('%H:%M:%S'))
            self.say(f'ACCEPTED {tid} {r.get("task_type")} scene={r.get("scene_type")!r} '
                     f'label={r.get("label")!r} pos={r.get("pos")} msg={r.get("message")!r} '
                     f'-> {ev}')
            self.send(200, {'status': 'accepted', 'group_id': gid, 'task_id': tid,
                            'message': 'Submission recorded', 'evaluation': ev})

        def query(self, body):
            ctype = self.headers.get('Content-Type', '')
            if 'json' in ctype:
                try:
                    d = json.loads(body.decode() or '{}')
                except ValueError:
                    d = {}
                fields = {k: str(v).encode() for k, v in d.items()}
                image = b'json'
            else:
                fields = parse_multipart(body, ctype)
                image = next((v for k, v in fields.items() if 'image' in k or 'file' in k), b'')
            group = next((v.decode(errors='replace') for k, v in fields.items()
                          if 'group' in k), '')
            prompt = next((v.decode(errors='replace') for k, v in fields.items()
                           if 'prompt' in k or k in ('text', 'question', 'query')), '')
            rid = str(uuid.uuid4())
            if not image:
                return self.send(422, {'success': False, 'group_id': group, 'request_id': rid,
                                       'error': {'code': 'missing_image',
                                                 'message': 'No image uploaded.'}})
            size = jpeg_size(image)
            if size and (size[0] > 1024 or size[1] > 768):
                self.say(f'413 image {size[0]}x{size[1]} from {group}')
                return self.send(413, {'success': False, 'group_id': group, 'request_id': rid,
                                       'error': {'code': 'image_dimensions_exceeded',
                                                 'message': 'Image must fit within 1024x768; '
                                                            'resize before uploading.'}})
            with state.lock:
                if group in state.busy:
                    self.say(f'429 {group}: a query is still running')
                    return self.send(429, {'success': False, 'group_id': group,
                                           'request_id': rid,
                                           'error': {'code': 'busy', 'message':
                                                     'One request per group at a time.'}})
                state.busy.add(group)
                state.n += 1
                k = state.n
            try:
                t0 = time.monotonic()
                a = state.args
                time.sleep(random.uniform(a.delay_min, max(a.delay_min, a.delay_max)))
                pl = prompt.lower()
                if 'is_warning_sign' in pl:          # scene_agnes: a zoomed sign crop
                    result = json.dumps({'is_warning_sign': True, 'hazard': 'high_voltage',
                                         'symbol': 'lightning bolt', 'confidence': 0.8})
                elif 'scene_confidence' in pl:         # scene_agnes: its own answer keys
                    result = json.dumps(agnes_answer(state.answers[(k - 1) % len(state.answers)]))
                elif 'curtain' in pl:
                    result = 'no' if random.random() < a.curtain_no else 'yes'
                elif 'qr' in pl and 'scene_type' not in pl:
                    result = json.dumps({'qr_text': KEY['M04']['message']})
                else:
                    result = json.dumps(state.answers[(k - 1) % len(state.answers)])
                dt = time.monotonic() - t0
                self.say(f'#{k} {group} image {size or "?"} {len(image) // 1024} kB, '
                         f'prompt {prompt[:50]!r}... -> {result[:120]} ({dt:.1f} s)')
                self.send(200, {'success': True, 'group_id': group, 'request_id': rid,
                                'result': result, 'processing_time_s': round(dt, 2)})
            finally:
                with state.lock:
                    state.busy.discard(group)
    return H


def serve(args, block=True):
    state = State(args)
    servers = [ThreadingHTTPServer((args.host, args.vlm_port), make_handler(state, 'vlm')),
               ThreadingHTTPServer((args.host, args.score_port), make_handler(state, 'score'))]
    for s in servers:
        s.daemon_threads = True
        threading.Thread(target=s.serve_forever, daemon=True).start()
    print(f'mock AI server: VLM http://{args.host}:{args.vlm_port} (POST any path, GET /health), '
          f'task report http://{args.host}:{args.score_port}/task_report (GET /results)',
          flush=True)
    if not block:
        return servers, state
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    for s in servers:
        s.shutdown()


def parser():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--host', default='0.0.0.0')
    p.add_argument('--vlm-port', type=int, default=8000)
    p.add_argument('--score-port', type=int, default=8001)
    p.add_argument('--delay-min', type=float, default=3.0)
    p.add_argument('--delay-max', type=float, default=5.0)
    p.add_argument('--delay', type=float, default=None, help='fixed delay (sets min and max)')
    p.add_argument('--curtain-no', type=float, default=0.0, help='chance a curtain answer is no')
    p.add_argument('--answers', default='', help='JSON list of scene answers to cycle through')
    return p


def main(argv=None):
    import sys
    argv = sys.argv[1:] if argv is None else argv
    # tolerate the --ros-args ... that ros2 launch appends
    if '--ros-args' in argv:
        argv = argv[:argv.index('--ros-args')]
    args = parser().parse_args(argv)
    if args.delay is not None:
        args.delay_min = args.delay_max = args.delay
    serve(args)


if __name__ == '__main__':
    main()
