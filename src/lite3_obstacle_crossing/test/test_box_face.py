"""A box tile next to the dog's cell is crossed through the shared edge (real dog 22 Nov: the
pipe tile tracked by a side face, the pre-stage walk strafed sideways)."""
import math
from types import SimpleNamespace

import pytest

from lite3_obstacle_crossing import crossing_manager as cmod
from lite3_obstacle_crossing.crossing_manager import CrossingManager


def track(x, y, yaw_deg, typ='terrain_cell'):
    q = SimpleNamespace(x=0.0, y=0.0, z=math.sin(math.radians(yaw_deg) / 2),
                        w=math.cos(math.radians(yaw_deg) / 2))
    return SimpleNamespace(id=1, type=typ, entry_pose=SimpleNamespace(
        position=SimpleNamespace(x=x, y=y, z=0.0), orientation=q))


def cm(robot):
    return SimpleNamespace(grid=((0.0, 0.0, 0.0), (-0.51, 4.59, -2.55, 2.55), 1.02),
                           robot=lambda f: robot, p={'global_frame': 'map'},
                           get_logger=lambda: SimpleNamespace(info=lambda m, **kw: None))


@pytest.mark.skipif(not cmod.BOX_TILES, reason='LITE3_BOX_TILES off')
def test_side_face_turned_to_the_shared_edge():
    o = CrossingManager.box_face_to_dog(cm((0.0, 0.0, 0.0)), track(1.2, 0.0, 90.0))
    p, q = o.entry_pose.position, o.entry_pose.orientation
    assert abs(p.x - 0.51) < 1e-6 and abs(p.y) < 1e-6
    assert abs(2 * math.atan2(q.z, q.w)) < 1e-6


def test_not_next_to_the_dog_unchanged():
    t = track(3.2, 0.0, 90.0)
    assert CrossingManager.box_face_to_dog(cm((0.0, 0.0, 0.0)), t) is t


def test_stairs_unchanged():
    t = track(1.2, 0.0, 90.0, 'stairs')
    assert CrossingManager.box_face_to_dog(cm((0.0, 0.0, 0.0)), t) is t
