import math
"""A track the detector dropped is still found by id for a crossing (542 r355 F)."""
from types import SimpleNamespace

from lite3_obstacle_crossing.crossing_manager import CrossingManager


def test_dropped_track_found_by_id():
    cm = SimpleNamespace(type_override={})
    cm.as_asked = lambda o: CrossingManager.as_asked(cm, o)
    cm.square_to_grid = lambda o: CrossingManager.square_to_grid(cm, o)
    cm.box_face_to_dog = lambda o: CrossingManager.box_face_to_dog(cm, o)
    cm.grid = None
    cm.curtain_on_cell_line = lambda o: CrossingManager.curtain_on_cell_line(cm, o)
    cm.remembered = lambda i, max_age=240.0: CrossingManager.remembered(cm, i, max_age)
    cm.robot = lambda frame: None
    cm.p = {'global_frame': 'map'}
    stairs = SimpleNamespace(id=38, type='stairs', confirmed=False, crossed=False)
    CrossingManager.on_obstacles(cm, SimpleNamespace(obstacles=[stairs]))
    CrossingManager.on_obstacles(cm, SimpleNamespace(obstacles=[]))     # dropped
    assert CrossingManager.find_track(cm, 38, 'stairs') is stairs
    assert CrossingManager.track_by_id(cm, 38) is stairs
    assert CrossingManager.find_track(cm, 39, 'stairs') is None
    assert CrossingManager.remembered(cm, 38, max_age=-1.0) is None


def test_onto_cell_line():
    from lite3_obstacle_crossing.explore import Bounds, CellMap
    from lite3_obstacle_crossing.mission_runner import MissionRunner
    # start at (0.5,0.5) facing +x on a 4 x 6 course from the corner (0,0)
    cm = SimpleNamespace(cells=CellMap(Bounds((0.5, 0.5, 0.0), -0.5, 5.62, -0.5, 3.58), 1.02))
    x, y = MissionRunner.onto_cell_line(cm, 1.43, -0.15, 0.0)
    assert abs(x - 1.43) < 1e-9 and abs(y - 0.51) < 1e-9
    x, y = MissionRunner.onto_cell_line(cm, 0.3, 1.2, math.pi / 2)
    assert abs(x - 0.51) < 1e-9 and abs(y - 1.2) < 1e-9


def test_square_to_grid_keeps_the_entry():
    from geometry_msgs.msg import Pose
    p = Pose()
    p.position.x, p.position.y = 1.16, 0.34
    yaw = math.radians(-27)
    p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    o = SimpleNamespace(id=3, type='terrain_cell', depth=1.6, entry_pose=p)
    sq = CrossingManager.square_to_grid(None, o)
    assert (sq.entry_pose.position.x, sq.entry_pose.position.y) == (1.16, 0.34)
    assert abs(sq.entry_pose.orientation.z) < 1e-9
    assert abs(sq.depth - 1.6 * math.cos(yaw)) < 1e-9
    assert o.depth == 1.6                        # the track itself untouched


def test_free_over_terrain():
    import numpy as np
    from geometry_msgs.msg import Pose
    from lite3_obstacle_crossing.explore import Grid
    from lite3_obstacle_crossing.mission_runner import MissionRunner
    data = np.zeros((40, 40), dtype=np.int16)
    data[:, 20:24] = 100                       # x 1.0-1.2 occupied
    g = SimpleNamespace(data=data, res=0.05,
                        cell=lambda x, y: (int(y / 0.05), int(x / 0.05)))
    p = Pose()
    p.position.x, p.position.y, p.orientation.w = 0.9, 1.0, 1.0
    blocks = SimpleNamespace(type='terrain_blocks', crossed=False, depth=0.6, face_width=1.0,
                             entry_pose=p)
    me = SimpleNamespace(obstacles=SimpleNamespace(obstacles=[blocks]),
                         config=SimpleNamespace(type_by_name=lambda n: None))
    me.point_on_track = lambda t, x, y, m: MissionRunner.point_on_track(me, t, x, y, m)
    assert MissionRunner.free_over_terrain(me, g, 0.5, 1.0, 0.0, max_range=1.5) == 1.5
    blocks.crossed = True
    assert MissionRunner.free_over_terrain(me, g, 0.5, 1.0, 0.0, max_range=1.5) < 0.55
    assert Grid  # imported for the real type's cell() convention


def test_room_cell_dead_end():
    from lite3_obstacle_crossing.explore import Bounds, CellMap
    from lite3_obstacle_crossing.mission_runner import MissionRunner
    cells = CellMap(Bounds((0.51, 0.51, 0.0), -0.51, 3.57, -0.51, 5.61), 1.02)
    cells.first = {(0, 0): 1, (0, 1): 2, (1, 1): 3}
    me = SimpleNamespace(cells=cells, obstacles=None,
                         items={'Room-4': {'type': 'room_bathroom', 'x': 1.62, 'y': 1.57}},
                         in_sight=lambda *a, **k: True)
    me.room_cells = lambda: MissionRunner.room_cells(me)
    assert me.room_cells() == {(1, 1)}
    assert not MissionRunner.cell_open_to(me, (1, 1), (2, 1))     # unvisited, from the room
    assert MissionRunner.cell_open_to(me, (1, 1), (0, 1))         # the way in
    assert MissionRunner.cell_open_to(me, (0, 1), (0, 2))         # not a room cell
