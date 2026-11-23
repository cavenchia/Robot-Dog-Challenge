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
    assert MissionRunner.stairs_in_wall(me, track(0.48, 2.67, 160))      # 542 platform edge
    assert not MissionRunner.stairs_in_wall(me, track(1.02, 2.67, 180))  # a cell from the wall
    assert not MissionRunner.stairs_in_wall(me, track(0.51, 3.06, 90))    # 546, edge column
    assert not MissionRunner.stairs_in_wall(me, track(0.15, 2.3, 0))      # facing in
    assert not MissionRunner.stairs_in_wall(me, track(0.06, 2.31, -179, 'curtain'))
    # 552 r437 F: the real flight along the north wall, seen side-on at yaw 145-150
    assert not MissionRunner.stairs_in_wall(me, track(2.48, 6.01, 145))
    assert not MissionRunner.stairs_in_wall(me, track(2.48, 6.01, 150))


def test_exit_gap_point_on_cell_border_moves_to_dog_side():
    logs = []
    me2 = SimpleNamespace(bounds=B, cells=SimpleNamespace(cell=1.02), log=logs.append)
    # 540 r289: gap 1.02-2.04 in the north wall, gap point read at x 2.0, dog came from x 1.5
    x, y = MissionRunner.gap_off_border(me2, 2.0, 6.1, 0.0, 1.0, (1.5, 5.0, 1.57))
    assert abs(x - 1.53) < 0.01 and abs(y - 6.1) < 0.01 and logs
    # a gap point in a cell's middle is kept
    assert MissionRunner.gap_off_border(me2, 1.6, 6.1, 0.0, 1.0, (1.5, 5.0, 0)) == (1.6, 6.1)
    # an east-wall gap: the wall runs along y
    x, y = MissionRunner.gap_off_border(me2, 4.1, 3.05, 1.0, 0.0, (3.5, 3.4, 0))
    assert abs(y - 3.57) < 0.01 and abs(x - 4.1) < 0.01
