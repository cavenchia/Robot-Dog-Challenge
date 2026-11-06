"""Fast checks (no ROS needed): random layouts are valid and repeatable, the Gazebo world matches
the heightfield the gait limits are checked on, and the scoring catches bad runs."""

import math
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from lite3_crossing_sim.fake_lite3 import build_world
from lite3_gazebo_sim import layout
from lite3_gazebo_sim.practice import CROSS_STANDOFF, score
from lite3_gazebo_sim.sdf_world import build_world_sdf


@pytest.mark.parametrize('seed', range(25))
def test_layouts_valid(seed):
    sc = layout.generate(seed)
    assert layout.check_layout(sc) == []
    assert sc == layout.generate(seed)
    assert {o['type'] for o in sc['world']} == {'stairs', 'terrain_triangles'}


def test_layouts_vary():
    poses = {(o['x'], o['y'], o['yaw_deg']) for s in range(10) for o in layout.generate(s)['world']}
    assert len(poses) == 20


def test_check_layout_rejects_overlap():
    sc = layout.generate(0)
    sc['world'][1].update(x=sc['world'][0]['x'], y=sc['world'][0]['y'])
    assert layout.check_layout(sc)


def _rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = map(lambda f: f, (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                                              math.cos(y), math.sin(y)))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _sdf_heights(sdf_text, model_name, res=0.01):
    """Max height of the top faces of a model's boxes on a grid, in the model frame."""
    root = ET.fromstring(sdf_text)
    model = [m for m in root.iter('model') if m.get('name') == model_name][0]
    pts = []
    for vis in model.iter('visual'):
        x, y, z, r, p, yw = map(float, vis.find('pose').text.split())
        sx, sy, sz = map(float, vis.find('geometry/box/size').text.split())
        R = _rpy_matrix(r, p, yw)
        us, vs = np.meshgrid(np.arange(-sx / 2, sx / 2 + 1e-9, res / 2),
                             np.arange(-sy / 2, sy / 2 + 1e-9, res / 2), indexing='ij')
        top = np.stack([us.ravel(), vs.ravel(), np.full(us.size, sz / 2)], axis=1)
        pts.append(top @ R.T + np.array([x, y, z]))
    pts = np.concatenate(pts)
    return pts


@pytest.mark.parametrize('kind', ['stairs', 'terrain_triangles', 'terrain_blocks',
                                  'terrain_troughs', 'terrain_slats', 'terrain_diagonal'])
def test_gazebo_geometry_matches_heightfield(kind):
    """What the Gazebo sensors see must be what the kinematic feet step on."""
    o = {'type': kind, 'x': 0.0, 'y': 0.0, 'yaw_deg': 0.0}
    if kind == 'terrain_blocks':
        o['seed'] = 3
    sdf = build_world_sdf({'world': [o], 'start': [-3, 0, 0]})
    pts = _sdf_heights(sdf, f'{kind}_0')
    world = build_world([o])
    res = 0.02
    i = np.floor(pts[:, 0] / res).astype(int)
    j = np.floor(pts[:, 1] / res).astype(int)
    i0, j0 = i.min(), j.min()
    grid = np.zeros((i.max() - i0 + 1, j.max() - j0 + 1))
    np.maximum.at(grid, (i - i0, j - j0), pts[:, 2])
    ii, jj = np.nonzero(grid > 0)
    u = (ii + i0 + 0.5) * res
    v = (jj + j0 + 0.5) * res
    hf = world.height(u, v)
    # skip cells right at an edge (the two grids put the edge in neighbouring cells)
    d = 0.02
    near = [world.height(u + du, v + dv) for du in (-d, 0, d) for dv in (-d, 0, d)]
    flat = np.ptp(np.stack(near), axis=0) < 0.03
    err = np.abs(grid[ii, jj] - hf)[flat]
    assert flat.sum() > 100
    assert np.mean(err < 0.015) > 0.97, f'{kind}: only {np.mean(err < 0.015):.0%} of cells agree'


def _perfect_report(sc):
    stagings = []
    for o in sc['world']:
        x, y, yaw = layout.staging_spot(layout.gt_entries(o)[0], CROSS_STANDOFF)
        stagings.append({'x': x + 0.02, 'y': y - 0.01, 'yaw_deg': math.degrees(yaw) + 1.0,
                         'gait': layout.SHAPES[o['type']]['gaits'][0]})
    ent = layout.gt_entries(sc['world'][0])[0]
    return {'complete': True, 'stagings': stagings,
            'status': {'fault': None, 'warnings': [], 'gait_log': sc['expect']['gait_log']},
            'detections': {'1': {'type': sc['world'][0]['type'], 'x': ent[0], 'y': ent[1],
                                 'confirmed': True}}}


def test_score_accepts_good_run():
    sc = layout.generate(4)
    ok, problems, _ = score(sc, _perfect_report(sc))
    assert ok, problems


def test_score_rejects_bad_runs():
    sc = layout.generate(4)
    rep = _perfect_report(sc)
    rep['stagings'][0]['y'] += 0.3              # stood 30 cm off to the side
    assert not score(sc, rep)[0]
    rep = _perfect_report(sc)
    rep['stagings'].pop()                       # never got to the second obstacle
    assert not score(sc, rep)[0]
    rep = _perfect_report(sc)
    rep['detections']['9'] = {'type': 'stairs', 'x': 50.0, 'y': 50.0, 'confirmed': True}
    assert not score(sc, rep)[0]
    rep = _perfect_report(sc)
    rep['status']['fault'] = '20 cm edge in gait rug_general'
    assert not score(sc, rep)[0]
