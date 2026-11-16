"""Frontier targets on an occupancy grid (no ROS)."""

import math

import numpy as np

from lite3_obstacle_crossing.explore import (Bounds, Grid, crosses_through_gap, find_frontiers,
                                              gap_share,
                                             path_inside, path_length)


def room(res=0.05):
    """6 x 4 m map: a known 4 x 4 m room (walls round it) with a 1 m doorway in its right wall;
    everything right of the room is unknown."""
    W, H = int(6 / res), int(4 / res)
    d = np.full((H, W), -1, dtype=np.int16)
    d[:, :int(4 / res)] = 0
    d[0, :int(4 / res)] = 100
    d[-1, :int(4 / res)] = 100
    d[:, 0] = 100
    wall = int(4 / res) - 1
    d[:, wall] = 100
    door = slice(int(1.5 / res), int(2.5 / res))
    d[door, wall] = 0
    return Grid(d, res, 0.0, 0.0)


def test_doorway_is_the_only_frontier():
    fr = find_frontiers(room())
    assert len(fr) == 1
    f = fr[0]
    assert abs(f.centroid[0] - 4.0) < 0.1 and abs(f.centroid[1] - 2.0) < 0.1
    assert 0.8 < f.size < 1.2
    # goal keeps clear of the door frame and faces out through the door
    assert f.goal is not None and abs(f.goal[1] - 2.0) < 0.3
    assert abs(math.atan2(math.sin(f.facing), math.cos(f.facing))) < math.radians(30)


def test_narrow_slit_has_no_goal_or_is_dropped():
    g = room()
    wall = int(4 / g.res) - 1
    g.data[:, wall] = 100
    g.data[int(2.0 / g.res):int(2.1 / g.res), wall] = 0      # 10 cm slit
    for f in find_frontiers(g):
        assert f.goal is None or f.size < 0.3


def test_bounds_in_start_frame():
    b = Bounds(start=(1.0, 1.0, math.pi / 2), xmin=-1.0, xmax=7.0, ymin=-5.0, ymax=1.0)
    assert b.inside(1.0, 7.5)            # 6.5 m ahead
    assert not b.inside(1.0, 8.5)        # past the far wall
    assert not b.inside(-0.5, 1.0)       # 1.5 m to the left
    ox, oy = b.outward(1.0, 7.9)
    assert abs(ox) < 1e-9 and oy > 0.99
    # just past the far wall, near the left corner: still out through the far wall
    # (nearest by distance was the left side, 0.05 m inside it)
    ox, oy = b.outward(0.05, 8.3)
    assert abs(ox) < 1e-9 and oy > 0.99
    assert path_inside([(1.0, 1.0), (2.0, 4.0)], b)
    assert not path_inside([(1.0, 1.0), (1.0, 9.0)], b)


def test_path_length():
    assert path_length([(0, 0), (3, 4), (3, 5)]) == 6.0


def test_exit_only_through_a_seen_gap():
    g = room()
    res = g.res
    # the floor seen through the doorway, 1 m beyond it
    g.data[int(1.5 / res):int(2.5 / res), int(4 / res):int(5 / res)] = 0
    b = Bounds((0.0, 0.0, 0.0), 0.0, 4.0, 0.0, 4.0)
    through = [(2.0, 2.0), (3.0, 2.0), (3.9, 2.0), (4.1, 2.0), (4.6, 2.0)]
    assert crosses_through_gap(through, b, g)
    # out over the right wall where nothing was seen (plan through unknown space)
    over = [(2.0, 3.5), (3.9, 3.5), (4.1, 3.5), (4.6, 3.5)]
    assert not crosses_through_gap(over, b, g)
    # never leaves the bounds
    assert not crosses_through_gap([(1.0, 1.0), (2.0, 2.0)], b, g)
    share, occ = gap_share(through, b, g)
    assert share == 1.0 and not occ
    sh, oc = gap_share(over, b, g)
    assert oc or sh < 0.5                    # a wall, or nothing seen there
    assert gap_share([(1.0, 1.0), (2.0, 2.0)], b, g) is None


# ---------------------------------------------------------------- walls never faced (curtains)
from lite3_obstacle_crossing.explore import line_of_sight, unseen_barriers  # noqa: E402


def closed_room(res=0.05):
    """room() with the doorway closed (a curtain is a wall on the SLAM map): no frontier is
    left, the space right of x = 4 is unknown."""
    g = room(res)
    g.data[:, int(4 / res) - 1] = 100
    return g


def arena(g):
    return Bounds((0.0, 0.0, 0.0), 0.0, 6.0, 0.0, 4.0)


def test_closed_doorway_leaves_no_frontier_but_a_barrier():
    g = closed_room()
    assert find_frontiers(g) == []
    bs = unseen_barriers(g, arena(g), [])
    assert bs
    for b in bs:
        assert abs(b.centroid[0] - 3.97) < 0.1
        assert b.normal[0] < -0.9          # free side is to the left (-x)
    covered = sum(b.size for b in bs)
    assert covered > 2.0                   # most of the 4 m wall (the ends are near the outline)


def test_barrier_faced_square_on_is_done():
    g = closed_room()
    seen = unseen_barriers(g, arena(g), [(2.5, 2.0, 0.0)])
    assert not any(abs(b.centroid[1] - 2.0) < 0.5 for b in seen)
    assert len(seen) < len(unseen_barriers(g, arena(g), []))


def test_passing_side_on_does_not_count():
    """Arena 3: the dog walked along beside the curtain and never faced it."""
    g = closed_room()
    views = [(3.4, y, math.pi / 2) for y in np.arange(0.5, 3.6, 0.2)]
    assert len(unseen_barriers(g, arena(g), views)) == len(unseen_barriers(g, arena(g), []))


def test_view_through_a_wall_does_not_count():
    g = closed_room()
    g.data[:, int(3.0 / g.res)] = 100      # another wall between the dog and the barrier
    assert not line_of_sight(g, (2.5, 2.0), (3.97, 2.0))
    near_wall = [b for b in unseen_barriers(g, arena(g), [(2.5, 2.0, 0.0)])
                 if abs(b.centroid[0] - 3.97) < 0.1 and abs(b.centroid[1] - 2.0) < 0.5]
    assert near_wall


def test_outline_and_open_rooms_are_not_barriers():
    """The arena outline has unknown behind it (outside), and the open doorway room has a
    frontier instead: neither gives a barrier."""
    g = room()
    bounds = Bounds((0.0, 0.0, 0.0), 0.0, 4.0, 0.0, 4.0)   # the room is the whole arena
    assert unseen_barriers(g, bounds, []) == []


def test_curtain_seen_through_by_slam_is_a_phantom_wall():
    """Arena 3 on the real Nav2 stack: the scan slice goes under the curtain, so SLAM maps the
    room behind it as free; the costmap (3D clouds) has it lethal. That strip is the thing to
    look at, from either side."""
    from lite3_obstacle_crossing.explore import phantom_walls
    g = room()
    g.data[:, :int(4 / g.res)] = 0
    g.data[0, :] = 100
    g.data[-1, :] = 100
    cost = Grid(np.zeros_like(g.data), g.res, 0.0, 0.0)
    cost.data[int(1.5 / g.res):int(2.5 / g.res), int(2.0 / g.res)] = 100     # 1 m curtain at x = 2
    bounds = Bounds((0.0, 0.0, 0.0), 0.0, 4.0, 0.0, 4.0)
    ph = phantom_walls(g, cost, bounds, [])
    assert len(ph) == 1 and ph[0].two_sided
    assert abs(ph[0].centroid[0] - 2.0) < 0.1 and abs(ph[0].centroid[1] - 2.0) < 0.1
    assert abs(ph[0].normal[0]) > 0.9                     # across the curtain
    assert 0.8 < ph[0].size < 1.2
    assert phantom_walls(g, cost, bounds, [(3.5, 2.0, math.pi)]) == []        # faced from behind
    assert len(phantom_walls(g, cost, bounds, [(2.5, 0.5, math.pi / 2)])) == 1  # side-on


def test_free_distance_to_the_wall_ahead():
    from lite3_obstacle_crossing.explore import free_distance
    g = room()                                   # walls at x = 0 and x ~ 4 (door at y 1.5-2.5)
    assert abs(free_distance(g, 1.0, 0.8, 0.0) - 2.95) < 0.1
    assert abs(free_distance(g, 3.0, 0.8, math.pi) - 3.0) < 0.1
    assert free_distance(g, 1.0, 2.0, 0.0, max_range=2.5) == 2.5    # out through the doorway


def test_cap_plan_shortens_from_the_end():
    from lite3_obstacle_crossing.obstacle_types import Segment, cap_plan
    plan = [Segment('rug_h_step', 1.0, 0.1), Segment('flat_slow', 1.0, 0.1)]
    assert [round(s.distance, 2) for s in cap_plan(plan, 1.4)] == [1.0, 0.4]
    assert [round(s.distance, 2) for s in cap_plan(plan, 0.8)] == [0.8]
    assert [round(s.distance, 2) for s in cap_plan(plan, 5.0)] == [1.0, 1.0]


def test_grid_route_goes_round_a_wall():
    from lite3_obstacle_crossing.explore import grid_route
    d = np.zeros((60, 60), np.int16)
    d[30, 0:45] = 100                       # a wall from the left, open on the right
    g = Grid(d, 0.05, 0.0, 0.0)
    route = grid_route(g, (0.5, 0.5), (0.5, 2.5))
    assert route is not None and math.hypot(route[-1][0] - 0.5, route[-1][1] - 2.5) < 0.35
    assert max(x for x, _ in route) > 2.25  # round the end of the wall
    d[30, :] = 100                          # closed
    assert grid_route(g, (0.5, 0.5), (0.5, 2.5)) is None


def test_free_cells_on_the_map_edge_are_a_frontier():
    d = np.zeros((40, 20), np.int16)             # all free, nothing unknown inside the array
    d[:, 0] = 100
    d[:, -1] = 100
    g = Grid(d, 0.05, 0.0, 0.0)
    fs = find_frontiers(g)
    assert any(f.centroid[1] > 1.8 for f in fs)  # the open far end


def test_gap_centre_moves_off_the_wall_end():
    from lite3_obstacle_crossing.explore import gap_centre
    # 6 x 8 m map at 5 cm; outline wall along y = 6 from x = 0 to 3, gap from 3 to 4, wall again
    d = np.zeros((160, 120), dtype=np.int16)
    d[119:122, 0:60] = 100
    d[119:122, 80:120] = 100
    g = Grid(d, 0.05, 0.0, 0.0)
    x, y = gap_centre(g, 3.0, 6.0, 0.0, 1.0)
    assert abs(x - 3.5) < 0.1 and abs(y - 6.0) < 1e-6
    # no open stretch nearby: unchanged
    assert gap_centre(g, 1.0, 6.0, 0.0, 1.0) == (1.0, 6.0)


def test_gap_stretch_tells_a_board_joint_from_the_exit():
    from lite3_obstacle_crossing.explore import gap_stretch
    # wall along y = 6 with the 1 m exit at x 3-4 and a 5 cm joint between boards at x = 1
    d = np.zeros((160, 120), dtype=np.int16)
    d[119:122, 0:60] = 100
    d[119:122, 80:120] = 100
    d[119:122, 20] = 0
    g = Grid(d, 0.05, 0.0, 0.0)
    assert gap_stretch(g, 3.5, 6.0, 0.0, 1.0)[2] > 0.8
    assert gap_stretch(g, 1.0, 6.0, 0.0, 1.0)[2] < 0.2


def test_gap_stretch_stops_at_the_corner_with_bounds():
    from lite3_obstacle_crossing.explore import Bounds, gap_stretch
    # 4 x 6 course, top wall y = 6 from x 0 to 3, the exit in the corner at x 3-4 and no wall
    # past x = 4 (the open hall): 1.9 m without the bounds, the exit's 1 m with them
    # (4x6b_boards round 159 seed 514)
    d = np.zeros((160, 120), dtype=np.int16)
    d[119:122, 0:60] = 100
    g = Grid(d, 0.05, 0.0, 0.0)
    b = Bounds((0.0, 0.0, 0.0), 0.0, 4.0, 0.0, 6.0)
    assert gap_stretch(g, 3.5, 6.0, 0.0, 1.0)[2] > 1.4
    assert 0.9 <= gap_stretch(g, 3.5, 6.0, 0.0, 1.0, bounds=b)[2] <= 1.2
    # with the east wall (x = 4, y 0-5.95) the east side at that corner is open only from its
    # end to 0.1 m past the corner, so the corner exit goes north, not east
    d[0:119, 79:82] = 100
    g = Grid(d, 0.05, 0.0, 0.0)
    assert gap_stretch(g, 4.0, 5.9, 1.0, 0.0, bounds=b)[2] < 0.5
    assert gap_stretch(g, 4.0, 5.9, 1.0, 0.0)[2] > 1.0


def test_seen_exit_gap_ignores_floor_seen_through_board_joints():
    from lite3_obstacle_crossing.explore import Bounds, seen_exit_gap
    # 4 x 6 course, outline wall at y = 6 with the exit at x 3-4 and a joint at x = 1;
    # free floor inside and beyond (y 6-7.5), unknown elsewhere
    d = -np.ones((160, 120), dtype=np.int16)
    d[0:150, 0:80] = 0
    d[119:122, 0:60] = 100
    d[119:122, 61:120] = 100
    d[119:122, 20] = 0
    g = Grid(d, 0.05, 0.0, 0.0)
    b = Bounds((0.0, 0.0, 0.0), 0.0, 4.0, 0.0, 6.0)
    assert not seen_exit_gap(g, b, [(1.0, 7.0)])
    d[119:122, 60:80] = 0
    assert seen_exit_gap(g, b, [(3.5, 7.0)])


def test_cell_map_depth_first():
    from lite3_obstacle_crossing.explore import Bounds, CellMap
    # a 3 x 3 course of 1 m cells, start in the middle of the bottom-left cell, facing +x
    cm = CellMap(Bounds((0.0, 0.0, 0.0), -0.5, 2.5, -0.5, 2.5))
    assert cm.cell == 1.0 and (cm.ni, cm.nj) == (3, 3)
    assert cm.visit(0.0, 0.0) and cm.current == (0, 0)
    assert not cm.visit(0.1, 0.1)                 # same cell
    assert cm.visit(1.0, 0.0)                     # (1, 0): a junction
    assert cm.visit(2.0, 0.0)                     # (2, 0): on down this branch
    # from (2, 0): (2, 1) continues the branch, (1, 1) is a branch off the junction behind
    adj_on, why_on = cm.adjust((2, 1))
    adj_back, why_back = cm.adjust((1, 1))
    assert why_on == 'branch' and why_back == 'backtrack' and adj_on < adj_back < 0
    # a cell already walked: a penalty, never chosen ahead of an untried branch
    adj_old, why_old = cm.adjust((0, 0))
    assert why_old == 'revisit' and adj_old > 0
    # the deepest junction first: a cell off (1, 0) beats one off the start cell (0, 0)
    assert cm.adjust((1, 1))[0] < cm.adjust((0, 1))[0]
    assert cm.far((2, 2)) == 4 and cm.on_outline((2, 1)) and not cm.on_outline((1, 1))
    assert cm.of(5.0, 0.0) is None


def test_dead_end_room():
    from lite3_obstacle_crossing.explore import Bounds, CellMap, cell_centre, dead_end_opening
    assert dead_end_opening([True, True, False, True]) == 2      # open behind: a room
    assert dead_end_opening([False, True, False, True]) is None   # a corridor
    cm = CellMap(Bounds((1.0, 2.0, math.pi / 2), -0.5, 2.5, -0.5, 2.5))
    (x, y), yaws = cell_centre(cm, (1, 0))
    # one cell ahead of a start facing +y in the map
    assert abs(x - 1.0) < 1e-9 and abs(y - 3.0) < 1e-9 and abs(yaws[0] - math.pi / 2) < 1e-9


def test_open_run_across_finds_the_doorway_from_its_edge():
    from lite3_obstacle_crossing.explore import open_run_across
    g = room()
    # standing at the doorway's lower end (y 1.5-2.5), facing out through the right wall
    run = open_run_across(g, 3.4, 1.55, 1.0, 0.0)
    assert run is not None
    lo, hi = run
    assert -0.15 <= lo <= 0.05 and 0.8 <= hi <= 1.0, run
    # facing a solid wall stretch: the nearest run is the doorway, above
    run = open_run_across(g, 3.4, 0.8, 1.0, 0.0)
    assert run is not None and run[0] > 0.5, run
