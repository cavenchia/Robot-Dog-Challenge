"""A stairs track that climbs into the outer wall is the wall's base, not stairs (540 r288)."""
import math
from types import SimpleNamespace

from geometry_msgs.msg import Pose

from lite3_obstacle_crossing.explore import Bounds
from lite3_obstacle_crossing.mission_runner import MissionRunner


def track(x, y, yaw_deg, kind='stairs'):
    p = Pose()
    p.position.x, p.position.y = x, y
    p.orientation.z = math.sin(math.radians(yaw_deg) / 2)
    p.orientation.w = math.cos(math.radians(yaw_deg) / 2)
    return SimpleNamespace(type=kind, entry_pose=p)


B = Bounds(start=(0.0, 0.0, 0.0), xmin=0.0, xmax=4.08, ymin=0.0, ymax=6.12)
me = SimpleNamespace(bounds=B)


def test_wall_base_read_as_stairs():
    assert MissionRunner.stairs_in_wall(me, track(0.06, 2.31, -179))


def test_real_stairs_kept():
    assert not MissionRunner.stairs_in_wall(me, track(1.0, 4.59, 0))      # 540's real one
    assert not MissionRunner.stairs_in_wall(me, track(0.51, 3.06, 90))    # 546, edge column
    assert not MissionRunner.stairs_in_wall(me, track(0.15, 2.3, 0))      # facing in
    assert not MissionRunner.stairs_in_wall(me, track(0.06, 2.31, -179, 'curtain'))
