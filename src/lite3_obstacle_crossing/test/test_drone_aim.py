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


def test_rpi_listener_token_ids_and_limit():
    tools = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'tools')
    sys.path.insert(0, os.path.abspath(tools))
    try:
        import drone_rpi_listener as rl
    finally:
        sys.path.pop(0)
    from http.server import ThreadingHTTPServer
    srv = ThreadingHTTPServer(('127.0.0.1', 0), rl.make_handler(
        rl.Launcher(dry_run=True, token='s3cret', max_launches=3, min_gap=0.0)))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    url = f'http://127.0.0.1:{srv.server_address[1]}'

    def post(path, launch_id=None, token='s3cret'):
        req = urllib.request.Request(
            url + path, data=json.dumps({'command': 'launch', 'id': launch_id}).encode(),
            method='POST', headers={'X-Launch-Token': token})
        try:
            with urllib.request.urlopen(req, timeout=2) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, None
    try:
        assert post('/launch', 'a', token='wrong')[0] == 401       # group 13 can't fire it
        assert post('/launch', 'a', token='')[0] == 401
        assert post('/launch', 'a') == (200, {'ok': True, 'dry_run': True})
        assert post('/launch', 'a')[1].get('already_done')         # a retry doesn't refire
        assert post('/launch', 'b')[0] == 200
        assert post('/launch', 'c')[0] == 200
        assert post('/launch', 'd')[0] == 409                      # 3 per run
        assert post('/arm', token='wrong')[0] == 401
        assert post('/arm')[0] == 200
        assert post('/launch', 'e')[0] == 200
    finally:
        srv.shutdown()

def hall_cloud(ball=(15.0, 1.0), floor_z=-0.365, seed=0):
    """A hall seen from the launch box: the ball (1.5 m, bottom 2 m up), a pillar, a wall,
    a balcony slab with its front, a person, the floor."""
    rng = np.random.default_rng(seed)
    pts = []
    # ball surface, the half facing the dog
    u = rng.normal(size=(300, 3))
    u /= np.linalg.norm(u, axis=1, keepdims=True)
    u = u[u[:, 0] < 0]
    c = np.array([ball[0], ball[1], floor_z + 2.0 + 0.75])
    pts.append(c + 0.75 * u)
    # pillar 0.6 m across at (9, -4), floor to 8 m
    z = rng.uniform(0, 8, 400)
    a = rng.uniform(0, 2 * math.pi, 400)
    pts.append(np.column_stack([9 + 0.3 * np.cos(a), -4 + 0.3 * np.sin(a), floor_z + z]))
    # wall at x = 25, floor to 6 m
    pts.append(np.column_stack([np.full(500, 25.0), rng.uniform(-10, 10, 500),
                                floor_z + rng.uniform(0, 6, 500)]))
    # balcony front at y = 8, 4-5.2 m up (its slab edge), nothing under it near
    pts.append(np.column_stack([rng.uniform(5, 20, 300), np.full(300, 8.0),
                                floor_z + rng.uniform(3.6, 5.2, 300)]))
    # a person at (6, 3), 1.75 m tall
    pts.append(np.column_stack([6 + rng.normal(0, 0.1, 100), 3 + rng.normal(0, 0.1, 100),
                                floor_z + rng.uniform(0, 1.75, 100)]))
    # floor
    pts.append(np.column_stack([rng.uniform(1, 20, 500), rng.uniform(-6, 6, 500),
                                np.full(500, floor_z)]))
    return np.vstack(pts)


@pytest.mark.parametrize('ball', [(15.0, 1.0), (14.0, -2.5), (18.0, 0.0), (8.0, 4.0)])
def test_find_ball_in_hall(ball):
    hit = da.find_ball(hall_cloud(ball))
    assert hit is not None
    b, rng_, height, n = hit
    assert abs(math.degrees(b - math.atan2(ball[1], ball[0]))) < 2.0
    assert abs(rng_ - math.hypot(*ball)) < 0.8
    assert 2.0 < height < 3.5


def test_find_ball_ignores_hall_without_ball():
    p = hall_cloud()
    near_ball = np.hypot(p[:, 0] - 15.0, p[:, 1] - 1.0) < 1.2
    assert da.find_ball(p[~near_ball]) is None


def test_find_ball_hint_rules_out_other_side():
    assert da.find_ball(hall_cloud((15.0, 1.0)), hint=math.pi) is None
    assert da.find_ball(hall_cloud((15.0, 1.0)), hint=0.0) is not None


def ball_scene(cx, cy=90, d=23, ball=(128, 128, 128), w=320, h=240):
    cv2 = pytest.importorskip('cv2')
    img = np.full((h, w, 3), 245, np.uint8)                     # white hall
    img[150:, :] = (200, 200, 200)                               # floor
    img[110:150, 0:60] = (60, 90, 140)                           # an arena board at the side
    img[95:150, 280:320] = (70, 100, 150)
    cv2.circle(img, (cx, cy), d // 2, ball, -1)
    return img


@pytest.mark.parametrize('cx', [40, 160, 250])
@pytest.mark.parametrize('ball', [(128, 128, 128), (255, 200, 40)])   # grey, glowing blue
def test_find_ball_image(cx, ball):
    hit = da.find_ball_image(ball_scene(cx, ball=ball))
    assert hit is not None and abs(hit[0] - cx) < 2 and 18 < hit[2] < 28


def test_find_ball_image_none_without_ball():
    img = ball_scene(160)
    img[60:120, 140:180] = 245
    assert da.find_ball_image(img) is None
@pytest.mark.parametrize('ball', [(240, 220, 40), (200, 40, 230), (40, 200, 60), (40, 60, 230)])
def test_find_glow_any_colour_in_warm_hall(ball):
    """Real hall 27 Nov: warm light (hue ~18, sat ~95), lit ball ~20 px across at 320x240 with
    two dark seams, a red sign and a purple '2' that are not round."""
    cv2 = pytest.importorskip('cv2')
    img = np.zeros((240, 320, 3), np.uint8)
    img[:] = (150, 185, 215)                                     # warm white-ish hall
    img[150:, :] = (120, 150, 170)                               # floor
    img[60:150, 30:38] = (40, 40, 200)                           # tall thin red lettering
    img[100:130, 120:140] = (150, 60, 120)                       # purple sign
    cv2.circle(img, (200, 110), 10, ball, -1)
    cv2.line(img, (200, 100), (200, 120), (90, 110, 120), 1)     # seam
    hit = da.find_glow(img)
    assert hit is not None and abs(hit[0] - 200) < 2 and abs(hit[1] - 110) < 2
    img[95:126, 185:216] = (150, 185, 215)                       # no ball
    assert da.find_glow(img) is None
