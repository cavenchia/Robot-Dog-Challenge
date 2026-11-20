import math

"""Scene rooms in dead-end cells (preview option, caven 2026-11-12)."""
from lite3_gazebo_sim.rooms import ROOMS
from lite3_gazebo_sim.shortcut_course import POSTER_W, QR_W, _room_wall_gap, shortcut_course


def _walled(sc, c, d):
    x0, y0 = c
    for w in (o for o in sc['world'] if o['type'] == 'wall'):
        if d[0]:
            x = x0 + (1 if d[0] > 0 else 0)
            if abs(w['x1'] - x) < 1e-3 and abs(w['x2'] - x) < 1e-3 and \
                    min(w['y1'], w['y2']) <= y0 + 0.05 and max(w['y1'], w['y2']) >= y0 + 0.95:
                return True
        else:
            y = y0 + (1 if d[1] > 0 else 0)
            if abs(w['y1'] - y) < 1e-3 and abs(w['y2'] - y) < 1e-3 and \
                    min(w['x1'], w['x2']) <= x0 + 0.05 and max(w['x1'], w['x2']) >= x0 + 0.95:
                return True
    return False


def test_rooms_only_in_dead_ends():
    for seed in range(600, 640):
        sc = shortcut_course(seed, cell=1.0, rooms=(4, 6), booklet=4)
        assert 4 <= len(sc['rooms']) <= 6
        assert len({r['type'] for r in sc['rooms']}) == min(len(sc['rooms']), len(ROOMS))
        for r in sc['rooms']:
            assert r['type'] in ROOMS
            c = tuple(r['cell'])
            sides = [d for d in ((1, 0), (-1, 0), (0, 1), (0, -1)) if not _walled(sc, c, d)]
            assert len(sides) == 1, (seed, c, sides)
        cur = next(o for o in sc['world'] if o['type'] == 'curtain')
        cc = (int(cur['x']), int(cur['y']))
        info = sc['arena_info']
        banned = {(0, 0), (int(info['exit'][0]), info['rows'] - 1), cc}
        for r in sc['rooms']:
            assert abs(r['cell'][0] - cc[0]) + abs(r['cell'][1] - cc[1]) > 1, (seed, r)
            assert tuple(r['cell']) not in banned, (seed, r)
        assert sorted(o['type'] for o in sc['objectives'] if o['type'].startswith('room_')) == \
            sorted(r['type'] for r in sc['rooms'])
        objs = [o for o in sc['objectives'] if not o['type'].startswith('room_')]
        types = sorted(o['type'] for o in objs)
        assert types.count('survivor') == 3 and types.count('qr_code') == 3, (seed, types)
        # QR codes and survivors only on a room's side wall (TA and caven, 2026-11-13), at most
        # one of each per room, clear of the props and of each other
        rooms_at = {tuple(r['cell']): r for r in sc['rooms']}
        seen = set()
        for o in objs:
            fy = math.radians(o['yaw_deg'])
            c = (int(o['x'] + 0.1 * math.cos(fy)), int(o['y'] + 0.1 * math.sin(fy)))
            assert c in rooms_at, (seed, o)
            r = rooms_at[c]
            assert (o['yaw_deg'] - r['yaw_deg']) % 180 != 0, (seed, o, r)   # a side wall
            assert (c, o['type']) not in seen, (seed, o)
            seen.add((c, o['type']))
            ry = math.radians(r['yaw_deg'])
            u = (o['x'] - r['x']) * math.cos(ry) + (o['y'] - r['y']) * math.sin(ry)
            left = math.cos(fy) * -math.sin(ry) + math.sin(fy) * math.cos(ry) < 0
            g = _room_wall_gap(r['type'], left)
            w = POSTER_W if o['type'] == 'survivor' else QR_W
            assert g[0] - 1e-3 <= u - w / 2 and u + w / 2 <= g[1] + 1e-3, (seed, o, r, g)
        for i, o in enumerate(objs):
            for q in objs[i + 1:]:
                if abs(o['yaw_deg'] - q['yaw_deg']) < 1 and math.dist((o['x'], o['y']),
                                                                       (q['x'], q['y'])) < 0.3:
                    raise AssertionError((seed, o, q))


def test_no_rooms_by_default():
    sc = shortcut_course(500, cell=1.0, booklet=4)
    assert 'rooms' not in sc


def test_board_walls_have_joints_and_slots():
    from lite3_gazebo_sim.sdf_world import board_boxes, board_holes, wall_model
    L, h = 0.985, 0.55
    boxes = board_boxes(L, h, board_holes(L, h))
    area = sum((b - a) * (d - c) for a, b, c, d in boxes)
    holes = sum((b - a) * (d - c) for a, b, c, d in board_holes(L, h))
    assert abs(area + holes - L * h) < 1e-9          # boxes cover the board except the holes
    sc = shortcut_course(602, cell=1.0, rooms=3, booklet=4)
    course = [o for o in sc['world'] if o['type'] == 'wall' and o.get('boards')]
    hall = [o for o in sc['world'] if o['type'] == 'wall' and not o.get('boards')]
    assert len(hall) == 4 and course
    four = {'type': 'wall', 'x1': 0, 'y1': 0, 'x2': 4, 'y2': 0, 'height': h, 'boards': True}
    assert wall_model(0, four).count('"b3_') > 0       # a 4 m wall is 4 boards


def test_short_board_wall_is_one_piece():
    from lite3_gazebo_sim.sdf_world import wall_model
    stub = {'type': 'wall', 'x1': 3.0, 'y1': 3.5, 'x2': 3.03, 'y2': 3.5, 'height': 0.55,
            'boards': True, 'thick': 0.02}
    assert '<visual name="w">' in wall_model(0, stub)


def test_booklet_v5_courses():
    """Booklet v5 (2026-11-14): 1.02 m cells, a 1 m curtain bar, two survivors and one QR code
    in a survivor's room, and the five missions."""
    for seed in range(540, 550):
        sc = shortcut_course(seed, rooms=(4, 6))
        assert sc['arena_info']['cell'] == 1.02
        cur = next(o for o in sc['world'] if o['type'] == 'curtain')
        assert cur['top'] == 1.0
        objs = sc['objectives']
        surv = [o for o in objs if o['type'] == 'survivor']
        qr = [o for o in objs if o['type'] == 'qr_code']
        assert len(surv) == 2 and len(qr) == 1
        assert qr[0]['room'] in {o['room'] for o in surv}
        ids = [m['id'] for m in sc['missions']]
        assert ids == ['M01', 'M02', 'M03', 'M04', 'M05']
        ex = next(s['explore'] for s in sc['mission']['steps'] if 'explore' in s)
        assert len(ex['missions']['rooms']) == 2 and ex['missions']['qr'] == 1
