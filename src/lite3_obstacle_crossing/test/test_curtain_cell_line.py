"""A curtain track a little off its column is crossed on the column's middle (552 r439 H b)."""
import math
from types import SimpleNamespace

from geometry_msgs.msg import Pose

from lite3_obstacle_crossing.crossing_manager import CrossingManager
from lite3_obstacle_crossing.ros_utils import pose_xyyaw


def track(x, y, yaw_deg, kind='curtain'):
    p = Pose()
    p.position.x, p.position.y = x, y
    p.orientation.z = math.sin(math.radians(yaw_deg) / 2)
    p.orientation.w = math.cos(math.radians(yaw_deg) / 2)
    return SimpleNamespace(type=kind, entry_pose=p)


# the sim's 4x6 course: start (0.51,0.51) facing +x, cells 1.02 m
me = SimpleNamespace(grid=((0.51, 0.51, 0.0), (-0.51, 3.57, -0.51, 5.61), 1.02))


def test_onto_column():
    o = CrossingManager.curtain_on_cell_line(me, track(3.31, 3.35, 92))
    x, y, _ = pose_xyyaw(o.entry_pose)
    assert abs(x - 3.57) < 1e-6 and abs(y - 3.35) < 1e-6


def test_along_x():
    o = CrossingManager.curtain_on_cell_line(me, track(2.0, 1.7, 0))
    x, y, _ = pose_xyyaw(o.entry_pose)
    assert abs(x - 2.0) < 1e-6 and abs(y - 1.53) < 1e-6


def test_kept():
    o = track(3.0, 3.35, 90)       # 0.45 m off a middle line (between two): left
    assert CrossingManager.curtain_on_cell_line(me, o) is o
    t = track(3.31, 3.35, 92, 'terrain_cell')
    assert CrossingManager.curtain_on_cell_line(me, t) is t
    assert CrossingManager.curtain_on_cell_line(SimpleNamespace(grid=None), o) is o
