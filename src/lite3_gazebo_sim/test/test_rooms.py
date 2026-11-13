import math

"""Scene rooms in dead-end cells (preview option, caven 2026-11-12)."""
from lite3_gazebo_sim.rooms import ROOMS
from lite3_gazebo_sim.shortcut_course import shortcut_course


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
        sc = shortcut_course(seed, rooms=3)
        assert len(sc['rooms']) == 3
        assert len({r['type'] for r in sc['rooms']}) == 3
        for r in sc['rooms']:
            assert r['type'] in ROOMS
            c = tuple(r['cell'])
            sides = [d for d in ((1, 0), (-1, 0), (0, 1), (0, -1)) if not _walled(sc, c, d)]
            assert len(sides) == 1, (seed, c, sides)
        cur = next(o for o in sc['world'] if o['type'] == 'curtain')
        cc = (int(cur['x']), int(cur['y']))
        for r in sc['rooms']:
            assert abs(r['cell'][0] - cc[0]) + abs(r['cell'][1] - cc[1]) > 1, (seed, r)
        for o in sc['objectives']:
            assert not (cc[0] - 0.06 <= o['x'] <= cc[0] + 1.06 and
                        cc[1] - 0.06 <= o['y'] <= cc[1] + 1.06), (seed, o)
        assert sorted(o['type'] for o in sc['objectives'] if o['type'].startswith('room_')) == \
            sorted(r['type'] for r in sc['rooms'])
        objs = [o for o in sc['objectives'] if not o['type'].startswith('room_')]
        types = sorted(o['type'] for o in objs)
        assert types.count('survivor') == 3 and 1 <= types.count('qr_code') <= 3, (seed, types)
        # QR codes only on a room's side wall (TA, 2026-11-13), survivors never in a room
        rooms_c = {tuple(r['cell']) for r in sc['rooms']}
        for o in objs:
            # the cell the panel faces into: step back from the wall along its facing
            fy = math.radians(o['yaw_deg'])
            c = (int(o['x'] + 0.1 * math.cos(fy)), int(o['y'] + 0.1 * math.sin(fy)))
            assert (c in rooms_c) == (o['type'] == 'qr_code'), (seed, o)
        info = sc['arena_info']
        banned = {(0, 0), (int(info['exit'][0]), info['rows'] - 1), cc}
        st = next(o for o in sc['world'] if o['type'] == 'stairs')
        y = math.radians(st['yaw_deg'])
        banned.add((int(st['x'] + 0.25 * math.cos(y)), int(st['y'] + 0.25 * math.sin(y))))
        cells = [(int(o['x']), int(o['y'])) for o in objs]
        assert len(set(cells)) == len(cells)          # one panel per cell
        assert not banned & set(cells), (seed, banned, cells)
        for o in objs:
            for r in sc['rooms']:
                if (int(o['x']), int(o['y'])) == tuple(r['cell']):
                    # a side wall: the panel faces across the room, not out of the back wall
                    assert (o['yaw_deg'] - r['yaw_deg']) % 180 != 0, (seed, o, r)


def test_no_rooms_by_default():
    sc = shortcut_course(500)
    assert 'rooms' not in sc


def test_board_walls_have_joints_and_slots():
    from lite3_gazebo_sim.sdf_world import board_boxes, board_holes, wall_model
    L, h = 0.985, 0.55
    boxes = board_boxes(L, h, board_holes(L, h))
    area = sum((b - a) * (d - c) for a, b, c, d in boxes)
    holes = sum((b - a) * (d - c) for a, b, c, d in board_holes(L, h))
    assert abs(area + holes - L * h) < 1e-9          # boxes cover the board except the holes
    sc = shortcut_course(602, rooms=3)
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
