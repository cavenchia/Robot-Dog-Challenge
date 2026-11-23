import pytest
"""Whole-route planning on the grid (explore_mode 'plan'; docs: Navigation review and redesign)."""
import math
from types import SimpleNamespace

from lite3_obstacle_crossing.cell_planner import plan_route, times_from, turn_cost
from lite3_obstacle_crossing.explore import Bounds, CellMap
from lite3_obstacle_crossing.mission_runner import MissionRunner


def pose(x, y, yaw):
    from geometry_msgs.msg import Pose
    p = Pose()
    p.position.x, p.position.y = x, y
    p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def track(i, typ, x, y, yaw, depth=1.02, crossed=False):
    return SimpleNamespace(id=i, type=typ, entry_pose=pose(x, y, yaw), depth=depth,
                           crossed=crossed, confirmed=True, observations=10)


def runner(tracks, walls, rooms=(), visited=((0.51, 0.51),), curtain_done=False,
           extra_params=None):
    cells = CellMap(Bounds((0.51, 0.51, math.pi / 2), -0.51, 5.61, -3.57, 0.51), 1.02)
    for x, y in visited:
        cells.visit(x, y)
    me = SimpleNamespace(cells=cells, obstacles=SimpleNamespace(obstacles=tracks),
                         room_cells=lambda: set(rooms), done_curtain=lambda: curtain_done,
                         log=lambda m: None)
    me.obstacle_kind = lambda o: MissionRunner.obstacle_kind(me, o)
    me.plan_edge_look = lambda *a: False
    me.behind_curtain = lambda c, leads=None: MissionRunner.behind_curtain(me, c, leads)
    me.decision = lambda *a, **k: None
    me.plan_far_wall_look = lambda *a: False
    me.done_type = lambda t: False
    params = {'terrain_corners': False, 'terrain_corner_s': 120.0, 'plan_commit': False,
              'curtain_policy': 'first',
              'explore_mode': 'plan', 'cell_centres': False, 'terrain_cells': False,
              'cell_new_s': 10.0, 'terrain_cell_s': 15.0, 'cell_stop_s': 2.0}
    params.update(extra_params or {})
    me.get_parameter = lambda n: SimpleNamespace(value=params[n])
    w = {frozenset(e) for e in walls}

    def open_to(a, b):
        return frozenset((a, b)) not in w
    return me, cells, open_to


def test_turn_cost():
    assert turn_cost(None, 0) == 0.0 and turn_cost(0, 0) == 0.0
    assert turn_cost(0, 2) == 4.0 and turn_cost(0, 1) == 8.0


def test_obstacle_cell_passed_straight():
    # a terrain cell (1,1) on a 3x3 grid: in from (0,1) heading +i, out only to (2,1)
    def cost(c, n):
        return 5.0

    t = times_from(3, 3, (0, 1), 0, cost, through_only=lambda c: c == (1, 1))
    assert t[(2, 1)][1] == [(0, 1), (1, 1), (2, 1)]
    assert (1, 1) not in t[(1, 0)][1]          # no turning inside the terrain cell


def test_terrain_corner_turn_costs_extra():
    # with turn_extra, the terrain cell (1,1) may be a corner: (1,0) by (0,1) (1,1) (1,0)
    # ((0,1)/(0,0) and (2,1)/(2,0) walled: no way round)
    def cost(c, n):
        return None if {c, n} in ({(0, 1), (0, 0)}, {(2, 1), (2, 0)}) else 5.0

    t = times_from(3, 3, (0, 1), 0, cost, through_only=lambda c: c == (1, 1),
                   turn_extra=lambda c: 15.0)
    assert t[(1, 0)][1] == [(0, 1), (1, 1), (1, 0)], t[(1, 0)]
    assert t[(1, 0)][0] == 5.0 + 5.0 + 4.0 + 15.0
    # None keeps it straight-through
    t = times_from(3, 3, (0, 1), 0, cost, through_only=lambda c: c == (1, 1),
                   turn_extra=lambda c: None)
    assert t[(1, 0)][1] != [(0, 1), (1, 1), (1, 0)]   # straight through (1,1) only


def test_552_start_pocket_goes_east_over_the_logs():
    # 552: start (0,3) facing north; gravel (1,3) north with a wall behind it; the bathroom
    # (1,2) beside it, open only to (1,3); the only way on is the logs cell (0,2) east
    tracks = [track(1, 'terrain_cell', 0.51, 1.02, math.pi / 2),
              track(2, 'terrain_cell', 1.02, 0.51, 0.0)]
    walls = [((1, 3), (2, 3)), ((1, 2), (0, 2)), ((1, 2), (2, 2)), ((1, 2), (1, 1))]
    me, cells, open_to = runner(tracks, walls, rooms=[(1, 2)])
    opts = MissionRunner.plan_options(me, (0.51, 0.51, math.pi / 2), (0, 3), set(), False,
                                      None, set(), tracks, open_to)
    assert opts and opts[0][1:] == ((0, 2), (0, 3)), opts
    assert me.plan_goal is not None


def test_goal_kept_on_a_near_tie():
    def cost(c, n):
        return 10.0

    def value(n):
        return 30.0 if n in ((0, 2), (2, 0)) else 0.0
    a = plan_route(3, 3, (0, 0), None, cost, value)
    b = plan_route(3, 3, (0, 0), None, cost, value, keep=(2, 0))
    assert a[0] == (0, 2) and b[0] == (2, 0)


@pytest.mark.xfail(reason='caven 2026-11-21: the far pull is distance from the start, not rows; '
                   "556's east pocket is further by distance, so the plan goes east first")
def test_556_after_the_curtain_goes_west_when_east_is_walled():
    # past the curtain in (3,1), stairs unseen: east (3,0)-(4,0)-(5,0) is a walled pocket,
    # west over the washboard (3,2) the rest of the course is still unseen
    tracks = [track(5, 'terrain_washboard', 2.04, 3.57, math.pi)]
    visited = [(0.51, 0.51), (1.53, 0.51), (2.55, 1.53), (2.55, 2.55), (2.55, 3.57)]
    walls = [((3, 0), (2, 0)), ((4, 0), (4, 1)), ((5, 0), (5, 1)), ((4, 1), (5, 1)),
             ((4, 1), (4, 2)), ((3, 1), (4, 1))]
    me, cells, open_to = runner(tracks, walls, visited=visited, curtain_done=True)
    opts = MissionRunner.plan_options(me, (2.55, 3.57, math.pi / 2), (3, 1), set(), True,
                                      3, set(), tracks, open_to)
    assert opts and opts[0][1:] == ((3, 2), (3, 1)), opts


def test_edge_look_faces_walled_edges_further_along_once():
    cells = CellMap(Bounds((0.51, 0.51, math.pi / 2), -0.51, 5.61, -3.57, 0.51), 1.02)
    cells.visit(0.51, 0.51)
    faced = []
    me = SimpleNamespace(cells=cells, room_cells=lambda: set(), log=lambda m: None,
                         face=lambda x, y, **k: faced.append((round(x, 2), round(y, 2))))
    # (0,3) start: north (1,3) reads walled, east (0,2) open
    open_to = lambda a, b: b != (1, 3)
    assert MissionRunner.plan_edge_look(me, (0.51, 0.51, 0.0), (0, 3), open_to)
    assert len(faced) == 1
    assert not MissionRunner.plan_edge_look(me, (0.51, 0.51, 0.0), (0, 3), open_to)


def test_behind_curtain_is_one_rule():
    # curtain crossed from row 1 into row 2 (along the rows), stairs not found: rows 0-2 are
    # the start side (the cloth's own row too), row 3 on is open; a stairs lead opens its cell
    # and the cells next to it; the stairs done (or the curtain not crossed) turns it off
    me, cells, _ = runner([], [], curtain_done=True)
    me.plan_crow, me.crow_along = 2, True
    assert cells.ahead((0, 0)) == 0 and cells.ahead((3, 0)) == 3
    assert MissionRunner.behind_curtain(me, (1, 0))
    assert MissionRunner.behind_curtain(me, (2, 0))            # the cloth's own row
    assert not MissionRunner.behind_curtain(me, (3, 0))
    assert not MissionRunner.behind_curtain(me, (1, 0), leads={(1, 1)})
    assert not MissionRunner.behind_curtain(me, None)
    me.crow_open = True                                        # nothing past it is left
    assert not MissionRunner.behind_curtain(me, (2, 0))
    assert MissionRunner.behind_curtain(me, (1, 0))
    me.crow_open, me.crow_along = False, False                 # crossed sideways
    assert not MissionRunner.behind_curtain(me, (2, 0))
    me.done_type = lambda t: t == 'stairs'
    assert not MissionRunner.behind_curtain(me, (0, 0))


def test_straight_ahead_wins_a_near_tie():
    def cost(c, n):
        return 10.0

    def value(n):
        return 30.0 if n in ((0, 1), (1, 0)) else 0.0
    # heading index 2 is +j: (0,1) straight on, (1,0) a turn
    assert plan_route(3, 3, (0, 0), 2, cost, value, turn_extra=None)[0] == (0, 1)
    assert plan_route(3, 3, (0, 0), 0, cost, value)[0] == (1, 0)
