"""Five-minute challenge courses: about 20 obstacles in 30 cells, flat platforms elsewhere."""

import pytest

from lite3_gazebo_sim.arena import _centre, gt_obstacles
from lite3_gazebo_sim.challenge_course import PLATFORM_H, TIME_LIMIT, challenge
from lite3_gazebo_sim.sdf_world import build_world_sdf


def _cell_of(x, y, cell):
    return (int(x // cell), int(y // cell))


@pytest.mark.parametrize('seed', range(8))
def test_challenge_course(seed):
    sc = challenge(seed)
    info = sc['arena_info']
    cell = info['cell']
    assert info['cols'] * info['rows'] == 30
    assert info['time_limit'] == TIME_LIMIT == sc['mission']['time_limit']
    kinds = [k for _, k, _ in gt_obstacles(sc)]
    assert kinds.count('stairs') == 1
    assert kinds.count('curtain') == 1
    assert len(kinds) - 1 >= 17                      # about 20 obstacles, curtain aside
    flat = {_cell_of(o['x'], o['y'], cell) for o in sc['world'] if o['type'] == 'floor_platform'}
    assert all(o['height'] == PLATFORM_H for o in sc['world'] if o['type'] == 'floor_platform')
    route = [tuple(c) for c in info['route']]
    stairs = next(o for o in sc['world'] if o['type'] == 'stairs')
    curtain = next(o for o in sc['world'] if o['type'] == 'curtain')
    # the stairs' front face sits on the edge it is entered from: nudge into the cell
    import math
    yaw = math.radians(stairs['yaw_deg'])
    sc_ = _cell_of(stairs['x'] + 0.05 * math.cos(yaw), stairs['y'] + 0.05 * math.sin(yaw), cell)
    k = route.index(sc_)
    assert route[k - 1] in flat and route[k + 1] in flat
    assert _cell_of(curtain['x'], curtain['y'], cell) in flat
    assert route[0] in flat and route[-1] in flat
    # every cell is either flat or holds exactly one obstacle
    assert len(flat) + len(kinds) - 1 == 30
    assert len(sc['objectives']) == 6
    assert _centre(route[0], cell) == tuple(sc['start'][:2])
    assert '<sdf' in build_world_sdf(sc)


@pytest.mark.parametrize('seed', range(4))
def test_narrow_challenge_course(seed):
    sc = challenge(seed, cols=3, rows=6, n_obstacles=12)
    kinds = [k for _, k, _ in gt_obstacles(sc)]
    assert kinds.count('stairs') == 1 and kinds.count('curtain') == 1
    assert 8 <= len(kinds) - 1 <= 12
    assert sc['arena_info']['cols'] == 3


@pytest.mark.parametrize('seed', range(300, 306))
def test_dense_grid_course(seed):
    # 4x5 with 70% obstacles (caven 2026-11-11): 14 of 20 cells, one stairs, one curtain
    sc = challenge(seed, cols=4, rows=5, n_obstacles=14, grid=True, open_share=0.5)
    kinds = [o['type'] for o in sc['world'] if o['type'] not in ('wall', 'floor_platform')]
    assert len(kinds) == 14
    assert kinds.count('stairs') == 1 and kinds.count('curtain') == 1
    build_world_sdf(sc)
