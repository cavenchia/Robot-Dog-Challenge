import numpy as np

from lite3_obstacle_crossing.step_edges import EDGE, edge_check


def _grid_with_edge_beside():
    res, w, h = 0.05, 60, 60
    data = np.zeros((h, w), dtype=np.int8)   # all seen flat floor
    # an edge line 0.50 m to the dog's right (dog at (1.5, 1.5) facing +x)
    j = int((1.5 - 0.50) / res)
    data[j, :] = EDGE
    return (0.0, 0.0, res, w, h, data.ravel())


def test_edge_beside_refuses():
    assert edge_check(_grid_with_edge_beside(), (1.5, 1.5, 0.0), 0.3, 0.25, 'back') is not None


def test_edge_behind_a_wall_does_not_count():
    walled = lambda x, y: y < 1.3          # a wall at y = 1.3 between the dog and the edge
    assert edge_check(_grid_with_edge_beside(), (1.5, 1.5, 0.0), 0.3, 0.25, 'back',
                      walled=walled) is None
