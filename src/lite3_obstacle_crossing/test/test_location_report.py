import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer

from lite3_obstacle_crossing.location_report import (
    FORMAT_VERSION, TaskReporter, find_word, make_report, parse_hints, to_arena, to_text)


def test_report_fields_and_text():
    r = make_report('group14_a141', 'qr_code', 'QR-2', 3.96, 5.5, 120.44, cell_size=1.0)
    assert r['format'] == FORMAT_VERSION
    assert r['item'] == 'qr_code' and r['name'] == 'QR-2'
    assert r['cell'] == [4, 6] and r['t'] == 120.4
    assert make_report('g', 'room_kitchen', 'Room-1', 0, 0, 0)['item'] == 'room'
    assert make_report('g', 'room_kitchen', 'Room-1', 0, 0, 0)['scene_type'] == 'kitchen'
    assert to_text(r).startswith('LOCATION REPORT | group14_a141 | qr_code | QR-2 | x=3.96 m')


def test_arena_frame_from_start_pose():
    # dog started at map (2, 1) facing map +y: map (2, 3.04) is 2 cells straight ahead
    start = (2.0, 1.0, math.pi / 2)
    ax, ay = to_arena(2.0, 3.04, start)
    assert abs(ax - 2.04) < 1e-9 and abs(ay) < 1e-9
    # and map (1, 1) is one metre to its left (+y in the arena frame)
    ax, ay = to_arena(1.0, 1.0, start)
    assert abs(ax) < 1e-9 and abs(ay - 1.0) < 1e-9


def test_wall_item_reported_at_the_room_cell_centre():
    # survivor on the wall between cell (2, 0) and (2, 1) (y = 0.51), dog scanned it from
    # inside cell (2, 1), about a metre out: the report is (2.04, 1.02), not the corridor
    r = make_report('g', 'survivor', 'S-1', 2.1, 0.51, 10, start=(0.0, 0.0, 0.0),
                    seen_from=(2.0, 1.5, -math.pi / 2))
    assert r['cell'] == [2, 1] and r['pos'] == [2.04, 1.02]


def test_find_word():
    assert find_word('This looks like a Cleaning Room with mops', ('kitchen', 'cleaning_room')) \
        == 'cleaning_room'
    assert find_word('A first aid box on the shelf', ('medical_kit', 'food')) == 'medical_kit'
    assert find_word('sign: HIGH-VOLTAGE', ('high_voltage',)) == 'high_voltage'
    assert find_word('nothing here', ('kitchen',)) == ''
    assert parse_hints('M01=clinic:medical_kit M02=:high_voltage M03=kitchen') == {
        'M01': ('clinic', 'medical_kit'), 'M02': ('', 'high_voltage'), 'M03': ('kitchen', '')}


def test_tasks_from_reports():
    tr = TaskReporter('', 'group14_a141', 'M03=kitchen')
    start = (0.0, 0.0, 0.0)
    room = make_report('g', 'room_kitchen', 'R', 2.04, 1.02, 5, start=start)
    assert tr.submit(room) == []                    # a room alone scores nothing
    qr = make_report('g', 'qr_code', 'QR', 2.04, 1.02, 6, start=start,
                     content='My friend is in the market.')
    (m04,) = tr.submit(qr)
    assert m04 == {'group_id': 'group14_a141', 'task_id': 'M04', 'task_type': 'qr',
                   'scene_type': 'kitchen', 'label': '', 'pos': None,
                   'message': 'My friend is in the market.'}
    s1 = make_report('g', 'survivor', 'S1', 2.04, 1.02, 7, start=start)
    (m03,) = tr.submit(s1)          # the kitchen survivor: M03, room from the room scan
    assert m03['task_id'] == 'M03' and m03['scene_type'] == 'kitchen' and m03['pos'] == [2.04, 1.02]
    s2 = make_report('g', 'survivor', 'S2', 0.0, 3.06, 9, start=start)
    (m05,) = tr.submit(s2)          # unknown room: the QR said market
    assert m05['task_id'] == 'M05' and m05['scene_type'] == 'market' and m05['pos'] == [0.0, 3.06]
    hz = make_report('g', 'room_workshop', 'R2', 3.06, 0.0, 12, start=start,
                     content='A workshop with a radioactive warning sign')
    (m02,) = tr.submit(hz)
    assert m02['task_id'] == 'M02' and m02['label'] == 'radioactive' and \
        m02['scene_type'] == 'workshop'


def test_posts_latest_result_to_server():
    got = []

    class H(BaseHTTPRequestHandler):
        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
            got.append(body)
            ok = body['scene_type'] in ('kitchen', 'market', 'workshop', 'clinic',
                                        'cleaning_room', '')
            ans = {'status': 'accepted' if ok else 'rejected', 'task_id': body['task_id']}
            data = json.dumps(ans).encode()
            self.send_response(200 if ok else 400)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, *a):
            pass

    srv = HTTPServer(('127.0.0.1', 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    logs = []
    tr = TaskReporter(f'http://127.0.0.1:{srv.server_port}/task_report', 'group14_a141',
                      log=logs.append)
    tr.submit(make_report('g', 'qr_code', 'QR', 0, 0, 1, start=(0, 0, 0), content='hello'))
    for _ in range(50):
        if got and any('accepted' in m for m in logs):
            break
        time.sleep(0.05)
    srv.shutdown()
    assert got and got[0]['task_id'] == 'M04' and got[0]['message'] == 'hello'
    assert any('M04: accepted' in m for m in logs)
