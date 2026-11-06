"""Random walled arenas: valid layouts, and the heightfield the kinematic dog walks on."""

import math

import pytest

from lite3_crossing_sim.world import World
from lite3_gazebo_sim.arena import BOOKLET_CELLS, gt_obstacles, generate, near_obstacle
from lite3_gazebo_sim.sdf_world import build_world_sdf
from lite3_obstacle_crossing.names import CELL_FILLS, thing_name

FILLS = {v: k for k, v in CELL_FILLS.items()}


def heightfield(sc):
    w = World(-1, 8, -1, 10, 0.02)
    for o in sc['world']:
        a = dict(o)
        k = thing_name(a)
        a.pop('type')
        yaw = math.radians(a.pop('yaw_deg', 0.0))
        if k == 'wall':
            w.add_wall(a['x1'], a['y1'], a['x2'], a['y2'], a.get('height', 0.6))
        elif k == 'stairs':
            w.add_stairs(a['x'], a['y'], yaw)
        elif k in FILLS:
            w.add_terrain_cell(a['x'], a['y'], yaw, FILLS[k], a['width'], a['depth'])
        elif k == 'terrain_blocks':
            w.add_terrain_blocks(a['x'], a['y'], yaw, a['width'], a['depth'], a['seed'])
        elif k == 'terrain_troughs':
            w.add_terrain_troughs(a['x'], a['y'], yaw, a['width'], a['depth'])
        elif k == 'curtain':
            w.add_curtain(a['x'], a['y'], yaw, a['gap'])
    return w


@pytest.mark.parametrize('seed', range(8))
def test_arena_has_each_obstacle_on_the_route(seed):
    sc = generate(seed)
    kinds = sorted(k for _, k, _ in gt_obstacles(sc))
    assert kinds[:2] == ['curtain', 'stairs'] and kinds[2] in BOOKLET_CELLS and len(kinds) == 3
    route = [tuple(c) for c in sc['arena_info']['route']]
    assert route[0] == (0, 0) and route[-1][1] == sc['arena_info']['rows'] - 1
    w = heightfield(sc)
    # start pose is clear, the exit point is outside the arena on open floor
    assert float(w.height(sc['start'][0], sc['start'][1])) == 0.0
    ex = sc['arena_info']['exit']
    assert ex[1] > sc['arena_info']['rows'] * sc['arena_info']['cell']
    # each obstacle's approach spot (1.1 m before its entry) is on clear floor
    for _, kind, ents in gt_obstacles(sc):
        x, y, yaw = ents[0]
        sx, sy = x - 1.1 * math.cos(yaw), y - 1.1 * math.sin(yaw)
        assert float(w.height(sx, sy)) == 0.0, (kind, sx, sy)
        assert near_obstacle(sc, x + 0.05 * math.cos(yaw), y + 0.05 * math.sin(yaw)) == kind


def test_sdf_builds():
    sdf = build_world_sdf(generate(1))
    assert sdf.count('<model name="wall_') > 8
    assert 'cloth_l' in sdf and 'step_up' in sdf and 'side_l' in sdf


def test_arena_with_the_lab_cells():
    """--terrain-kinds terrain_blocks terrain_troughs: the lab's real cells, named as such."""
    sc = generate(5, n_terrain=2, terrain_kinds=('terrain_blocks', 'terrain_troughs'))
    kinds = {k for _, k, _ in gt_obstacles(sc)}
    assert kinds - {'curtain', 'stairs'} <= {'terrain_blocks', 'terrain_troughs'}
    sdf = build_world_sdf(sc)
    for k in kinds - {'curtain', 'stairs'}:
        assert f'<model name="{k}_' in sdf
    w = heightfield(sc)
    for _, kind, ents in gt_obstacles(sc):
        x, y, yaw = ents[0]
        sx, sy = x - 1.1 * math.cos(yaw), y - 1.1 * math.sin(yaw)
        assert float(w.height(sx, sy)) == 0.0, (kind, sx, sy)


def test_sdf_model_names_are_thing_names():
    sc = {'world': [{'type': 'terrain_cell', 'fill': 'diag', 'x': 0, 'y': 0, 'yaw_deg': 0,
                     'width': 1.9, 'depth': 1.1},
                    {'type': 'terrain_box', 'x': 3, 'y': 0, 'yaw_deg': 0}],
          'start': [-3, 0, 0]}
    sdf = build_world_sdf(sc)
    assert '<model name="terrain_diagonal_0">' in sdf
    assert '<model name="terrain_triangles_1">' in sdf
