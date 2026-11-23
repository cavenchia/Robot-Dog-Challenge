"""terrain_classifier on synthetic cells built from the measurements in notes/obstacles.md.

These scenes are MY model of the cells (blocks 15 cm cubes of 10-20 cm with empty slots, two
15-20 degree wedges, four 10 cm deep troughs with 6 cm slats, a 10 cm level step). They check the
logic. They do not prove it on the real cells: replay your bags (terrain_replay.py) for that.
"""
import math

import numpy as np
import pytest

from lite3_obstacle_crossing.terrain_classifier import (
    ClassifierParams, Voter, classify_points, depth_to_points, floor_height, to_robot_frame)

U0 = 1.2                       # the cell's front edge, m ahead of the dog


def scene(kind, edge=U0, skew_deg=0.0, seed=0, n=40000, noise=0.008):
    rng = np.random.default_rng(seed)
    u = rng.uniform(0.3, 2.4, n)
    v = rng.uniform(-0.5, 0.5, n)
    d = u - edge - v * math.tan(math.radians(skew_deg))      # depth into the cell, edge-aligned
    h = np.zeros(n)
    inside = (d >= 0) & (d < 1.2)
    if kind == 'step':
        h[inside] = 0.10
    elif kind == 'blocks':
        bu, bv = np.floor(d / 0.15).astype(int), np.floor((v + 0.5) / 0.15).astype(int)
        r = np.random.default_rng(seed + 100)
        base = r.uniform(0.10, 0.20, (9, 9))
        base = 0.5 * base + 0.5 * np.roll(base, 1, 0)         # neighbours differ by a few cm
        empty = r.random((9, 9)) < 0.3
        empty[0, :] = False                                   # the front row is whole
        top = np.where(empty, 0.0, base)
        h[inside] = top[np.clip(bu[inside], 0, 8), np.clip(bv[inside], 0, 8)]
    elif kind == 'triangles':
        t = math.tan(math.radians(17))
        up = inside & (d < 0.55)
        down = inside & (d >= 0.55)
        h[up] = d[up] * t
        h[down] = 0.55 * t - (d[down] - 0.55) * t
    elif kind == 'troughs_side':                              # troughs run along the dog's travel
        pv = np.mod(v + 0.5, 0.31)
        h[inside] = np.where(pv[inside] < 0.06, 0.10, 0.0)
        h[inside & (d < 0.06)] = 0.10
    elif kind == 'troughs':
        ph = np.mod(d, 0.31)
        h[inside] = np.where(ph[inside] < 0.06, 0.10, 0.0)    # slat 6 cm, trough 25 cm
        h[inside & (d < 0.06)] = 0.10                         # the front rim
    return u, v, h + rng.normal(0, noise, n)


@pytest.mark.parametrize('seed', [0, 1, 2])
@pytest.mark.parametrize('kind', ['flat', 'step', 'blocks', 'triangles', 'troughs'])
def test_each_cell_is_recognised(kind, seed):
    g = classify_points(*scene(kind, seed=seed))
    assert g.kind == kind, (kind, g.kind, g.reason, g.scores, g.features)
    assert g.score >= 0.5


def test_edge_distance_is_reported():
    g = classify_points(*scene('step', edge=1.4))
    assert g.features['edge_dist'] == pytest.approx(1.4, abs=0.06)


def test_a_cell_further_off_than_max_edge_dist_gets_no_verdict():
    g = classify_points(*scene('troughs', edge=2.1))
    assert g.kind == 'unknown' and 'away' in g.reason


def test_nothing_ahead_is_unknown_not_flat():
    g = classify_points(np.array([]), np.array([]), np.array([]))
    assert g.kind == 'unknown'


def test_edge_skew_is_measured():
    g = classify_points(*scene('step', skew_deg=15.0))
    assert g.features['edge_skew_deg'] == pytest.approx(15.0, abs=4.0)
    assert abs(classify_points(*scene('step')).features['edge_skew_deg']) < 3.0


def test_troughs_running_along_the_travel_direction_are_found_too():
    for seed in range(3):
        g = classify_points(*scene('troughs_side', seed=seed))
        assert g.kind == 'troughs', (g.kind, g.reason, g.scores, g.features)


def test_blocks_are_not_taken_for_ramps_or_troughs():
    kinds = {classify_points(*scene('blocks', seed=s)).kind for s in range(6)}
    assert kinds <= {'blocks', 'unknown'}


def test_voter_needs_agreement():
    v = Voter(n=6, need=4, share=0.6)
    for s in range(3):
        v.add(classify_points(*scene('troughs', seed=s)))
    assert v.decision() is None                      # 3 known guesses: not enough yet
    v.add(classify_points(*scene('troughs', seed=3)))
    d = v.decision()
    assert d['kind'] == 'troughs' and d['edge_dist'] == pytest.approx(U0, abs=0.06)
    for s in range(4, 9):
        v.add(classify_points(*scene('blocks', seed=s)))
    assert v.decision()['kind'] == 'blocks'


def test_floor_height_from_the_points_in_front_of_the_feet():
    u, v, h = scene('step', edge=1.2)
    assert floor_height(u, v, h + 0.25) == pytest.approx(0.25, abs=0.02)


def test_depth_image_to_points_and_robot_frame():
    img = np.zeros((4, 4), np.uint16)
    img[2, 3] = 1500                                  # 1.5 m straight ahead of the camera axis
    K = [100.0, 0, 3.0, 0, 100.0, 2.0, 0, 0, 1]
    p = depth_to_points(img, K, stride=1)
    assert p.shape == (1, 3) and p[0, 2] == pytest.approx(1.5) and p[0, 0] == pytest.approx(0.0)
    u, v = to_robot_frame(np.array([[2.0, 1.0, 0.0]]), (1.0, 1.0), math.pi / 2)
    assert u[0] == pytest.approx(0.0, abs=1e-9) and v[0] == pytest.approx(-1.0)
