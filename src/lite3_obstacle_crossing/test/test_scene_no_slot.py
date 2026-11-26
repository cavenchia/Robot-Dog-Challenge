"""scene_agnes.no_slot, loaded from the source alone (scene_agnes needs cv2 and ROS)."""
import ast
import os

SRC = os.path.join(os.path.dirname(__file__), '..', 'lite3_obstacle_crossing', 'scene_agnes.py')


def _no_slot():
    tree = ast.parse(open(SRC).read())
    fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'no_slot')
    ns = {}
    exec(compile(ast.Module([fn], []), SRC, 'exec'), ns)
    return ns['no_slot']


def test_no_slot_rejection_is_pending():
    f = _no_slot()
    assert f({'status': 'rejected', 'reason': 'No active competition slot'})
    assert f({'status': 'error', 'detail': 'no active competition slot for group'})


def test_other_replies_are_not_pending():
    f = _no_slot()
    assert not f({'status': 'accepted', 'reason': 'No active competition slot'})
    assert not f({'status': 'rejected', 'reason': 'wrong cell'})
    assert not f(None)


def test_qr_room_hint():
    import re
    tree = ast.parse(open(SRC).read())
    fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'qr_room_hint')
    st = next(n for n in tree.body if isinstance(n, ast.Assign) and
              getattr(n.targets[0], 'id', '') == 'SCENE_TYPES')
    ns = {'re': re}
    exec(compile(ast.Module([st, fn], []), SRC, 'exec'), ns)
    f = ns['qr_room_hint']
    assert f('My friend is in the market.') == 'market'
    assert f('My friend is at the Fitness Center!') == 'fitness_centre'
    assert f('hello there') is None
