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
        for o in sc['objectives']:
            for r in sc['rooms']:
                assert not (r['cell'][0] - 0.01 <= o['x'] <= r['cell'][0] + 1.01 and
                            r['cell'][1] - 0.01 <= o['y'] <= r['cell'][1] + 1.01), (seed, o)
        assert [o['type'] for o in sc['objectives']].count('survivor') == 3


def test_no_rooms_by_default():
    sc = shortcut_course(500)
    assert 'rooms' not in sc
