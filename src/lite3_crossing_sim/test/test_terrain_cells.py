"""The made-up terrain cells: walkable in RUG General, same shape in Gazebo and the heightfield."""


import numpy as np
import pytest

from lite3_crossing_sim.terrain_cells import NEW_CELLS, boxes, cell_grid, height_func


@pytest.mark.parametrize('kind', NEW_CELLS)
def test_cell_is_general_gait_terrain(kind):
    g = cell_grid(kind, seed=7)
    assert g.max() <= 0.11 + 1e-9                  # RUG General is rated for 12 cm
    assert g.max() > 0.04                          # and the flat gaits (4 cm) are not enough
    # no step inside the cell beyond what General takes
    assert np.abs(np.diff(g, axis=0)).max() <= 0.11 and np.abs(np.diff(g, axis=1)).max() <= 0.11


@pytest.mark.parametrize('kind', NEW_CELLS)
def test_gazebo_boxes_match_the_heightfield(kind):
    f = height_func(kind, seed=7)
    for name, (su, sv, sz), (cu, cv, cz) in boxes(kind, seed=7):
        if name.startswith(('side', 'floor')):
            continue
        top = cz + sz / 2
        h = f(np.array([cu]), np.array([cv]))[0]
        assert abs(h - top) < 1e-6, (name, h, top)


def test_cells_differ_by_seed_only_where_random():
    assert not np.array_equal(cell_grid('terrain_rubble', seed=1),
                              cell_grid('terrain_rubble', seed=2))
    assert np.array_equal(cell_grid('terrain_logs', seed=1), cell_grid('terrain_logs', seed=2))
