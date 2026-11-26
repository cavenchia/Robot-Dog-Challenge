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


def test_no_qr_text_room_hint():
    """caven 26 Nov: the QR message never decides a survivor's room (no QR-text hint for M05)."""
    src = open(SRC).read()
    for word in ('qr_room_hint', 'QR_HINT', 'hint_m05', 'SCENE_QR_HINT_M05'):
        assert word not in src, word
