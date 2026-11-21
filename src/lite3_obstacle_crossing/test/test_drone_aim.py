"""Aiming at the drone target in the final cell (drone_aim.py) and the RPi listener."""

import json
import math
import os
import sys
import threading
import urllib.error
import urllib.request

import numpy as np
import pytest

from lite3_obstacle_crossing import drone_aim as da


def cell_scan(open_deg, open_width=80.0, wall=0.5, far=8.0, n=360, entry_deg=None):
    """A 360 deg scan from the middle of a 1 m cell: walls 0.5 m away, one side missing
    (the hall, far) and optionally the entry side open onto the course (walls ~1.5 m)."""
    angle_min = -math.pi
    inc = 2 * math.pi / n
    r = []
    for i in range(n):
        a = math.degrees(angle_min + i * inc)
        d = wall
        if abs((a - open_deg + 180) % 360 - 180) < open_width / 2:
            d = far
        elif entry_deg is not None and abs((a - entry_deg + 180) % 360 - 180) < 40:
            d = 1.6
        r.append(d)
    return r, angle_min, inc


@pytest.mark.parametrize('open_deg', [0.0, 45.0, 90.0, -90.0, 180.0, -170.0, 175.0])
def test_open_bearing_finds_missing_wall(open_deg):
    r, a0, inc = cell_scan(open_deg)
    b, width, mean = da.open_bearing(r, a0, inc)
    assert abs(math.degrees(da.wrap(b - math.radians(open_deg)))) < 2.0
    assert math.degrees(width) == pytest.approx(80.0, abs=3.0)


def test_open_bearing_prefers_far_side_over_entry():
    # the entry side opens onto the course (walls 1.6 m away), the missing wall onto the hall
    r, a0, inc = cell_scan(90.0, open_width=60.0, entry_deg=-90.0)
    b, _, _ = da.open_bearing(r, a0, inc, open_dist=1.5)
    assert abs(math.degrees(b) - 90.0) < 2.0


def test_open_bearing_inf_counts_as_far_and_slits_ignored():
    r, a0, inc = cell_scan(-45.0)
    r = [float('inf') if x > 1 else x for x in r]
    r[0:5] = [9.0] * 5                   # a 5 deg board gap behind: too narrow
    b, _, _ = da.open_bearing(r, a0, inc)
    assert abs(math.degrees(b) + 45.0) < 2.0


def test_open_bearing_none_when_boxed_in():
    assert da.open_bearing([0.5] * 360, -math.pi, 2 * math.pi / 360) is None
    assert da.open_bearing([], 0.0, 0.01) is None


def test_pixel_bearing():
    assert da.pixel_bearing(320, 640, 69.0) == pytest.approx(0.0)
    assert math.degrees(da.pixel_bearing(0, 640, 69.0)) == pytest.approx(34.5, abs=0.01)
    assert math.degrees(da.pixel_bearing(640, 640, 69.0)) == pytest.approx(-34.5, abs=0.01)


def test_search_yaws_start_near_guess_and_cover():
    ys = [math.degrees(a) for a in da.search_yaws([0.0, math.radians(90)], 30.0, 180.0)]
    assert ys[0] == 0.0
    assert ys[1] == pytest.approx(90.0)
    assert ys[2] == pytest.approx(120.0) and ys[3] == pytest.approx(60.0)
    # every 30 deg heading is visited once
    assert len({round(y) % 360 for y in ys}) == len(ys) == 12
    assert da.search_yaws([], 45.0, 90.0)[0] == 0.0


def test_parse_hsv():
    assert da.parse_hsv_ranges('0,1,2,3,4,5; 6,7,8,9,10,11') == [((0, 1, 2), (3, 4, 5)),
                                                                ((6, 7, 8), (9, 10, 11))]
    with pytest.raises(ValueError):
        da.parse_hsv_ranges('1,2,3')


def test_find_colour_red_blob():
    cv2 = pytest.importorskip('cv2')
    img = np.full((480, 640, 3), 200, np.uint8)
    cv2.circle(img, (500, 240), 40, (0, 0, 220), -1)      # red in BGR
    hit = da.find_colour(img, da.parse_hsv_ranges('0,120,80,10,255,255;170,120,80,179,255,255'))
    assert hit is not None and abs(hit[0] - 500) < 2 and abs(hit[1] - 240) < 2
    assert da.pixel_bearing(hit[0], 640, 69.0) < 0          # right of centre
    assert da.find_colour(np.full((480, 640, 3), 200, np.uint8),
                          da.parse_hsv_ranges('0,120,80,10,255,255')) is None


def test_find_aruco():
    cv2 = pytest.importorskip('cv2')
    if not hasattr(cv2, 'aruco'):
        pytest.skip('no cv2.aruco')
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    gen = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    tag = gen(d, 7, 120)
    img = np.full((480, 640), 255, np.uint8)
    img[180:300, 100:220] = tag
    hit = da.find_aruco(cv2.cvtColor(img, cv2.COLOR_GRAY2BGR), 'DICT_4X4_50', (7,))
    assert hit is not None and abs(hit[0] - 160) < 3
    assert da.find_aruco(cv2.cvtColor(img, cv2.COLOR_GRAY2BGR), 'DICT_4X4_50', (8,)) is None


def test_rpi_listener_fires_once():
    tools = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'tools')
    sys.path.insert(0, os.path.abspath(tools))
    try:
        import drone_rpi_listener as rl
    finally:
        sys.path.pop(0)
    from http.server import ThreadingHTTPServer
    srv = ThreadingHTTPServer(('127.0.0.1', 0), rl.make_handler(rl.Launcher(dry_run=True)))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    url = f'http://127.0.0.1:{srv.server_address[1]}'

    def post(path):
        req = urllib.request.Request(url + path, data=json.dumps({'command': 'launch'}).encode(),
                                     method='POST')
        try:
            with urllib.request.urlopen(req, timeout=2) as r:
                return r.status
        except urllib.error.HTTPError as e:
            return e.code
    try:
        assert post('/launch') == 200
        assert post('/launch') == 409          # never twice without re-arming
        assert post('/arm') == 200
        assert post('/launch') == 200
    finally:
        srv.shutdown()
