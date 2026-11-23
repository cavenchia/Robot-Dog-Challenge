"""A well-seen track does not creep: E real_712l's curtain 8 moved 1.0 m in 50 s, a step at
a time, off the real curtain."""
import numpy as np

from lite3_obstacle_crossing.obstacle_types import Tracker
from test_rail_stairs import cand


def test_track_pinned_after_30_looks():
    tr = Tracker()
    for k in range(30):
        tr.update([cand()], ['curtain'], 0.1 * k)
    x0 = tr.tracks[0].x
    for k in range(40):
        c = cand()
        c.entry_xy = np.array([2.5 + 0.02 * (k + 1), 3.3])    # creeping away, 0.8 m in all
        tr.update([c], ['curtain'], 3.0 + 0.1 * k)
    t = [t for t in tr.tracks if t.observations >= 30][0]
    assert abs(t.x - x0) < 0.4
