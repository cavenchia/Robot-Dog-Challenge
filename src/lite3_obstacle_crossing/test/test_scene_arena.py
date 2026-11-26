"""arena:=A|B (caven 26 Nov): a reply filed under another course is flagged."""
import importlib
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))


def _f():
    import pytest
    pytest.importorskip('cv2')          # scene_agnes needs OpenCV (not in every test container)
    os.environ.setdefault('SCENE_GROUP_ID', '')
    mod = importlib.import_module('lite3_obstacle_crossing.scene_agnes')
    return mod.arena_mismatch


def test_arena_mismatch():
    f = _f()
    assert f({'status': 'accepted', 'course': 'A'}, 'B') == 'A'
    assert f({'status': 'accepted', 'course': 'B'}, 'B') == ''
    assert f({'status': 'accepted', 'course': 'practice_B'}, 'B') == ''
    assert f({'status': 'accepted', 'course': 'a'}, 'A') == ''
    assert f({'status': 'accepted'}, 'B') == ''          # no course in the reply: nothing to say
    assert f({'status': 'accepted', 'course': 'A'}, '') == ''   # no arena set: no check
    assert f(None, 'B') == ''
