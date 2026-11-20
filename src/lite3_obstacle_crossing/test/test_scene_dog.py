"""Scene reading on the dog (docs/SCENE_ON_DOG.md): spotter geometry and detectors on synthetic
frames, the SCENE reader against the mock AI server, and the mock's booklet checks. No ROS."""
import json
import math
import time
import urllib.request
from types import SimpleNamespace

import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')

from lite3_obstacle_crossing import mock_ai_server, scene_vision as sv, vlm  # noqa: E402
from lite3_obstacle_crossing.scene import SceneView, SCENE, summarize  # noqa: E402

BH = 0.30


def wall_depth(dcam, dist, angle_deg):
    """Depth image of a vertical wall whose surface faces back at the dog turned angle_deg,
    passing dist m ahead of base_link along x; the floor elsewhere is 0 (no reading)."""
    a = math.radians(angle_deg)
    n = np.array([math.cos(a), math.sin(a), 0.0])      # wall normal, away from the dog
    o = np.array([sv.CAM_X, 0.0, sv.CAM_Z + BH])
    vv, uu = np.mgrid[0:dcam.h, 0:dcam.w].astype(float)
    X, Y = (uu - dcam.cx) / dcam.fx, (vv - dcam.cy) / dcam.fy
    c, s = math.cos(sv.CAM_PITCH), math.sin(sv.CAM_PITCH)
    d = np.stack([c - Y * s, -X, -s - Y * c], axis=-1)
    t = (dist - n @ o) / (d @ n)
    z = o[2] + t * d[..., 2]
    depth = np.where((t > 0) & (z > 0.0) & (z < 0.65), t, 0.0)
    return depth.astype(np.float32)


@pytest.mark.parametrize('angle', [0.0, 25.0, -30.0])
def test_locate_wall_panel(angle):
    color = sv.Intrinsics.from_fov(640, 400, 86.0)
    dcam = sv.Intrinsics.from_fov(640, 400, 90.0)
    depth = wall_depth(dcam, 1.5, angle)
    loc = sv.locate((290, 150, 350, 210), color, depth, dcam, base_height=BH)
    assert loc is not None
    # the panel faces back at the dog: facing = wall normal + 180 deg
    want_face = (angle + 180.0 + 180.0) % 360.0 - 180.0
    assert abs(((loc['face_deg'] - want_face) + 180) % 360 - 180) < 6.0
    assert loc['flat'] is True
    assert 1.0 < loc['range'] < 1.6 and abs(loc['bearing_deg']) < 12.0
    assert loc['top'] < 0.65


def test_tall_thing_is_not_on_a_wall():
    # a person 3 m out, seen at the top of the picture -> top well above an arena wall
    color = sv.Intrinsics.from_fov(640, 400, 86.0)
    dcam = sv.Intrinsics.from_fov(640, 400, 90.0)
    depth = np.full((400, 640), 3.0, np.float32)
    loc = sv.locate((280, 0, 360, 120), color, depth, dcam, base_height=BH)
    assert loc is not None and loc['top'] > 0.85


def test_qr_decode_and_size_range():
    if not hasattr(cv2, 'QRCodeEncoder'):
        pytest.skip('OpenCV < 4.6 has no QRCodeEncoder to draw a test code')
    enc = cv2.QRCodeEncoder.create()
    code = enc.encode('My friend is in the market.')
    code = cv2.resize(code, (120, 120), interpolation=cv2.INTER_NEAREST)
    img = np.full((400, 640, 3), 180, np.uint8)
    img[140:260, 260:380] = cv2.cvtColor(code, cv2.COLOR_GRAY2BGR)
    out = sv.decode_qr(img)
    assert [t for t, _ in out] == ['My friend is in the market.']
    color = sv.Intrinsics.from_fov(640, 400, 86.0)
    loc = sv.locate_without_depth(sv.qr_box(out[0][1]), color, 0.12, base_height=BH)
    assert 0.2 < loc['range'] < 1.0


def test_hazard_triangle():
    img = np.full((400, 640, 3), (90, 120, 150), np.uint8)        # plywood-ish
    pts = np.array([[320, 120], [260, 230], [380, 230]], np.int32)
    cv2.fillPoly(img, [pts], (0, 210, 255))                        # yellow (BGR)
    cv2.polylines(img, [pts], True, (0, 0, 0), 4)
    cv2.circle(img, (320, 195), 14, (0, 0, 0), -1)                 # the symbol
    hits = sv.hazard_signs(img)
    assert len(hits) == 1
    u1, v1, u2, v2, _ = hits[0]
    assert 250 <= u1 <= 270 and 370 <= u2 <= 390
    assert sv.hazard_signs(np.full((400, 640, 3), (90, 120, 150), np.uint8)) == []


def test_tracker_ids():
    tr = sv.ItemTracker()
    a = tr.update('qr_code', 1.0, 2.0)
    b = tr.update('qr_code', 1.2, 2.1, 'hello')
    c = tr.update('survivor', 1.1, 2.0)
    d = tr.update('qr_code', 3.0, 2.0)
    assert a is b and a['name'] == 'hello' and c['id'] != a['id'] and d['id'] != a['id']
    assert c['name'] == 'Survivor-1' and d['name'] == 'QR-2'


# ---------------------------------------------------------------- mock servers + SCENE


@pytest.fixture(scope='module')
def mock():
    args = mock_ai_server.parser().parse_args(
        ['--host', '127.0.0.1', '--vlm-port', '18000', '--score-port', '18001',
         '--delay', '0.2'])
    servers, state = mock_ai_server.serve(args, block=False)
    yield state
    for s in servers:
        s.shutdown()


def jpeg(w, h):
    ok, buf = cv2.imencode('.jpg', np.zeros((h, w, 3), np.uint8))
    return buf.tobytes()


def test_vlm_roundtrip_and_limits(mock):
    url = 'http://127.0.0.1:18000/query'
    assert vlm.health(url)['status'] == 'ok'
    assert vlm.jpeg_size(jpeg(1280, 800)) == (1280, 800)
    assert vlm.ask(url, 'group14_a141', 'curtain?', jpeg=jpeg(640, 400)) == 'yes'
    assert vlm.ask(url, 'group14_a141', 'x', jpeg=jpeg(1280, 800), timeout=2.0) is None  # 413
    ans = vlm.parse_json(vlm.ask(url, 'group14_a141', 'scene_type?', jpeg=jpeg(640, 400)))
    assert ans['scene_type'] in mock_ai_server.SCENE_TYPES + ('none',)


def test_compressed_jpeg_goes_as_is():
    data = jpeg(800, 600)
    msg = SimpleNamespace(format='jpeg', data=data)
    assert vlm.image_to_jpeg(msg) == data
    big = SimpleNamespace(format='jpeg', data=jpeg(1280, 800))
    assert vlm.jpeg_size(vlm.image_to_jpeg(big)) == (1024, 640)


def test_parse_json_fenced():
    assert vlm.parse_json('```json\n{"scene_type": "clinic"}\n```')['scene_type'] == 'clinic'
    assert vlm.parse_json('no json') is None


def post(url, obj):
    req = urllib.request.Request(url, data=json.dumps(obj).encode(), method='POST',
                                 headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=3) as r:
            return json.loads(r.read())
    except urllib.error.HTTPError as e:
        return json.loads(e.read())


def test_task_report_practice_mode(mock):
    url = 'http://127.0.0.1:18001/task_report'
    good = {'group_id': 'group14_a141', 'task_id': 'M01', 'task_type': 'object',
            'scene_type': 'clinic', 'label': 'medical_kit', 'pos': [3.0, 2.2], 'message': ''}
    r = post(url, good)
    assert r['status'] == 'accepted' and r['group_id'] == 'group14'
    assert r['evaluation'] == {'label': True, 'scene_type': True, 'pos': True}
    r = post(url, dict(good, scene_type='office'))
    assert r['status'] == 'rejected' and r['reason'] == 'Invalid scene_type'
    r = post(url, dict(good, group_id='group14'))
    assert r['status'] == 'rejected'
    r = post(url, {'group_id': 'group14_a141', 'task_id': 'M04', 'task_type': 'qr',
                   'scene_type': '', 'label': '', 'pos': None,
                   'message': 'My friend is in the market.'})
    assert r['evaluation'] == {'message': True}


class FakeRunner:
    def __init__(self, img, params):
        self.scene_image = (time.monotonic(), img)
        self.params = dict(params)
        self.items_now = []
        self.published = []
        self.log_lines = []

    def get_logger(self):
        return SimpleNamespace(info=self.log_lines.append, warn=self.log_lines.append,
                               error=self.log_lines.append)

    def has_parameter(self, n):
        return n in self.params

    def declare_parameter(self, n, v):
        self.params.setdefault(n, v)

    def get_parameter(self, n):
        return SimpleNamespace(value=self.params[n])


def test_scene_dog_mode_room(mock, monkeypatch):
    img = SimpleNamespace(format='jpeg', data=jpeg(640, 400))
    r = FakeRunner(img, {'scene_reader': 'dog', 'vlm_url': 'http://127.0.0.1:18000/query',
                         'team_id': 'group14_a141'})
    got = []
    monkeypatch.setattr(SceneView, 'publish_result',
                        lambda self, content, kind=None: got.append((content, kind)))
    v = SceneView(r, {'id': 4, 'name': 'Room-1', 'type': 'room_unknown'}, 1.0, 2.0, 30.0)
    assert SCENE(v) is None                         # the VLM answers in the background
    end = time.monotonic() + 5
    while not got and time.monotonic() < end:
        time.sleep(0.05)
    assert got, r.log_lines
    content, kind = got[0]
    assert kind is None or kind.startswith('room_')


def test_scene_dog_mode_qr_from_spotter():
    r = FakeRunner(None, {'scene_reader': 'dog'})
    r.items_now = [{'id': 7, 'type': 'qr_code', 'name': 'QR-1', 'text': 'hello there'}]
    v = SceneView(r, {'id': 7, 'name': 'QR-1', 'type': 'qr_code'}, 0, 0, 1.0)
    assert SCENE(v) == 'hello there'


def test_scene_default_is_sim_reader():
    r = FakeRunner(None, {})
    v = SceneView(r, {'id': 1, 'name': 'Room-1', 'type': 'room_x'}, 0, 0, 1.0)
    assert SCENE(v) is None and r.params['scene_reader'] == 'none'


def test_summarize():
    ans = {'scene_type': 'kitchen', 'objects': ['utensils'], 'hazards': ['high_voltage']}
    assert summarize('hazard', ans) == ('kitchen high_voltage utensils', None)
    assert summarize('room_unknown', ans) == ('kitchen utensils high_voltage', 'room_kitchen')
    assert summarize('survivor', ans) == ('kitchen', None)
    assert summarize('survivor', {'scene_type': 'office'}) == ('none', None)


def test_hazard_symbols_sheet():
    # the ten example symbols the organisers shared (2026-11-16)
    import os
    img = cv2.imread(os.path.join(os.path.dirname(__file__), 'data', 'hazard_symbols.png'))
    assert len(sv.hazard_signs(img)) == 10
    assert len(sv.hazard_signs(cv2.resize(img, None, fx=0.35, fy=0.35))) == 10


def test_vlm_discovers_endpoint():
    import threading
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    spec = {'paths': {'/analyze': {'post': {'requestBody': {'content': {
        'multipart/form-data': {'schema': {'properties': {
            'group': {'type': 'string'}, 'prompt': {'type': 'string'},
            'file': {'type': 'string', 'format': 'binary'}}}}}}}}}}
    got = {}

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def reply(self, code, obj):
            b = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header('Content-Length', str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            self.reply(200, spec) if self.path == '/openapi.json' else self.reply(404, {})

        def do_POST(self):
            body = self.rfile.read(int(self.headers['Content-Length']))
            if self.path != '/analyze':
                return self.reply(404, {'detail': 'Not Found'})
            got['body'] = body
            self.reply(200, {'success': True, 'result': 'yes'})

    srv = ThreadingHTTPServer(('127.0.0.1', 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    url = f'http://127.0.0.1:{srv.server_port}/query'
    assert vlm.ask(url, 'group14_a141', 'curtain?', jpeg=jpeg(64, 48)) == 'yes'
    assert b'name="file"' in got['body'] and b'name="group"' in got['body']
    srv.shutdown()
