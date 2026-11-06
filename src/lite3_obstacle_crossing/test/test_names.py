"""The names in names.py and the types in obstacles.yaml agree (docs/NAMING.md)."""

import os
import re

from lite3_obstacle_crossing import names
from lite3_obstacle_crossing.obstacle_types import load_config

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'obstacles.yaml')
NAME = re.compile(r'^[a-z][a-z0-9]*(_[a-z0-9]+)*$')


def test_every_detector_type_is_a_right_answer_for_some_thing():
    types = {t.name for t in load_config(CONFIG).types}
    answers = {a for v in names.DETECTED_AS.values() for a in v}
    assert answers <= types, answers - types
    assert types <= answers, types - answers


def test_every_crossing_has_an_answer():
    assert set(names.DETECTED_AS) == set(names.CROSSINGS)


def test_names_follow_the_pattern():
    every = list(names.CROSSINGS) + list(names.ROOMS) + [names.SURVIVOR, names.QR_CODE]
    every += [t.name for t in load_config(CONFIG).types]
    for n in every:
        assert NAME.match(n), n
    assert all(r.startswith(names.ROOM_PREFIX) for r in names.ROOMS)


def test_old_names_still_map():
    assert names.thing_name({'type': 'terrain_box'}) == 'terrain_triangles'
    assert names.thing_name({'type': 'terrain_cell', 'fill': 'diag'}) == 'terrain_diagonal'
    assert names.thing_name({'type': 'terrain_cell'}) == 'terrain_slats'
    assert names.thing_name({'type': 'stairs'}) == 'stairs'
