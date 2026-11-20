"""The CURTAIN hook (docs/CURTAIN_FUNCTION.md): the check's sim stand-in, the VLM client and
the default crossing."""
import json
import math
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from types import SimpleNamespace

from lite3_obstacle_crossing import vlm
from lite3_obstacle_crossing.curtain import (CURTAIN, CURTAIN_CHECK, CurtainRun, CurtainView,
                                             sim_check)


class FakeManager:
    def __init__(self, **p):
        self.p = {'global_frame': 'map', 'curtain_check': 'sim', 'curtain_truth': '',
                  'curtain_check_error': 0.0, 'curtain_check_time': 0.0,
                  'vlm_url': '', 'vlm_group': 'group14', 'vlm_timeout': 2.0, **p}
        self.calls = []

    def get_logger(self):
        return SimpleNamespace(info=print, warn=print, error=print)

    def staging_pose(self, o, standoff):
        x, y, yaw = o.entry
        return x - standoff * math.cos(yaw), y - standoff * math.sin(yaw), yaw

    def robot(self, frame):
        return (0.5, 2.5, 0.0)

    def send_vel(self, *a):
        pass

    def run_plan(self, o, plan, gh):
        self.calls.append(('run_plan', o, plan))


def scenario(tmp_path):
    f = tmp_path / 'sc.yaml'
    f.write_text('world:\n- {type: curtain, x: 1.5, y: 2.5, yaw_deg: 0}\n'
                 '- {type: terrain_blocks, x: 3.0, y: 0.5, yaw_deg: 0}\n')
    return str(f)


def test_sim_check_answers_from_the_truth(tmp_path):
    cm = FakeManager(curtain_truth=scenario(tmp_path))
    real = SimpleNamespace(type='curtain', id=1, entry=(1.4, 2.5, 0.0))
    fake = SimpleNamespace(type='curtain', id=2, entry=(3.0, 0.5, 0.0))
    assert CURTAIN_CHECK(CurtainView(cm, real)) is True
    assert CURTAIN_CHECK(CurtainView(cm, fake)) is False
    assert abs(CurtainView(cm, real).distance() - 0.9) < 1e-6
    # through the cell beside it (1 m off sideways, same axis): not the curtain (558 r445 B)
    beside = SimpleNamespace(type='curtain', id=3, entry=(1.0, 3.5, 0.0))
    assert CurtainView(cm, beside).truth() is False
    # always wrong at error rate 1: two "no"s on the real one give it up
    cm.p['curtain_check_error'] = 1.0
    assert sim_check(CurtainView(cm, real)) is False
    assert CURTAIN_CHECK(CurtainView(cm, real)) is False
    # one wrong "no" is asked again: first ask wrong, second right, the third decides
    import random
    draws = iter([0.01, 0.9, 0.9])
    orig = random.random
    random.random = lambda: next(draws)
    try:
        cm.p['curtain_check_error'] = 0.05
        assert CURTAIN_CHECK(CurtainView(cm, real)) is True
        # on a fake: right "no", wrong "yes", right "no" gives it up
        draws = iter([0.9, 0.01, 0.9])
        assert CURTAIN_CHECK(CurtainView(cm, fake)) is False
    finally:
        random.random = orig
    # no scenario known: can't tell
    cm.p['curtain_truth'] = ''
    assert sim_check(CurtainView(cm, real)) is None


def test_off_and_no_image_cannot_tell():
    o = SimpleNamespace(type='curtain', id=1, entry=(1.4, 2.5, 0.0))
    assert CURTAIN_CHECK(CurtainView(FakeManager(curtain_check='off'), o)) is None
    assert CURTAIN_CHECK(CurtainView(FakeManager(curtain_check='vlm'), o)) is None


def test_yes_no():
    assert vlm.yes_no('Yes.') is True and vlm.yes_no(' no') is False
    assert vlm.yes_no('{"answer": "yes"}') is True
    assert vlm.yes_no('maybe') is None and vlm.yes_no(None) is None


def test_vlm_client_round_trip():
    got = {}

    class H(BaseHTTPRequestHandler):
        def do_POST(self):
            body = self.rfile.read(int(self.headers['Content-Length']))
            got['body'] = body
            out = json.dumps({'success': True, 'group_id': 'group14', 'result': 'yes'}).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.end_headers()
            self.wfile.write(out)

        def log_message(self, *a):
            pass

    srv = HTTPServer(('127.0.0.1', 0), H)
    threading.Thread(target=srv.handle_request, daemon=True).start()
    url = f'http://127.0.0.1:{srv.server_port}/analyze'
    assert vlm.ask(url, 'group14', 'curtain?', jpeg=b'\xff\xd8fake\xff\xd9') == 'yes'
    assert b'name="group_id"' in got['body'] and b'group14' in got['body']
    assert b'curtain?' in got['body'] and b'\xff\xd8fake' in got['body']
    srv.server_close()
    # nothing listening: None, quickly
    assert vlm.ask(url, 'group14', 'x', jpeg=b'x', timeout=1.0) is None


def test_default_curtain_runs_the_plan():
    cm = FakeManager()
    o = SimpleNamespace(type='curtain', entry_step_height=0.0, depth=0.1)
    CURTAIN(CurtainRun(cm, None, o, ['seg']))
    assert cm.calls == [('run_plan', o, ['seg'])]
