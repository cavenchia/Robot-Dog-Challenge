"""Random walled arenas: valid layouts, and the heightfield the kinematic dog walks on."""

import math

import pytest

from lite3_crossing_sim.world import World
from lite3_gazebo_sim.arena import gt_obstacles, generate, near_obstacle
from lite3_gazebo_sim.sdf_world import build_world_sdf


def heightfield(sc):
    w = World(-1, 8, -1, 10, 0.02)
    for o in sc['world']:
        a = dict(o)
        k = a.pop('type')
        yaw = math.radians(a.pop('yaw_deg', 0.0))
        if k == 'wall':
            w.add_wall(a['x1'], a['y1'], a['x2'], a['y2'], a.get('height', 0.6))
        elif k == 'stairs':
            w.add_stairs(a['x'], a['y'], yaw)
        elif k == 'terrain_cell':
            w.add_terrain_cell(a['x'], a['y'], yaw, a['fill'], a['width'], a['depth'])
        elif k == 'curtain':
            w.add_curtain(a['x'], a['y'], yaw, a['gap'])
    return w


@pytest.mark.parametrize('seed', range(8))
def test_arena_has_each_obstacle_on_the_route(seed):
    sc = generate(seed)
    kinds = sorted(k for _, k, _ in gt_obstacles(sc))
    assert kinds == ['curtain', 'stairs', 'terrain_cell']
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
