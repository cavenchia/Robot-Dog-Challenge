import pytest
import os
from types import SimpleNamespace

from lite3_obstacle_crossing.obstacle_types import load_config


@pytest.fixture(autouse=True)
def _no_box_tiles(monkeypatch):
    # these stairs models have no handrails: the LITE3_BOX_TILES "no rails, step over 14 cm"
    # rule is tested in test_rail_stairs.py
    from lite3_obstacle_crossing import obstacle_types
    monkeypatch.setattr(obstacle_types, 'BOX_TILES', False)


CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'obstacles.yaml')


def cand(step, width, depth, maxh, inner):
    return SimpleNamespace(entry_step_height=step, face_width=width, depth=depth,
                           max_height=maxh, clearance=0.0, inner_height=inner)


def test_real_stairs_win_the_tie_by_their_handrails():
    """stc_1319 #1, the real stairs from the LiDAR (medians, 21 Nov): read as triangles before."""
    cfg = load_config(CONFIG)
    assert cfg.classify(cand(0.121, 0.96, 0.48, 0.78, 0.317)) == 'stairs'


def test_same_shape_without_tall_posts_stays_triangles():
    cfg = load_config(CONFIG)
    assert cfg.classify(cand(0.121, 0.96, 0.48, 0.60, 0.317)) == 'terrain_triangles'


def test_stairs_outside_the_overlap_unchanged():
    cfg = load_config(CONFIG)
    # a 15 cm first step is past the triangles' 0.13: stairs whatever the posts read
    assert cfg.classify(cand(0.15, 0.80, 0.45, 0.30, 0.25)) == 'stairs'
