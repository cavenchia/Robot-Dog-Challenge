import math

from lite3_navigation.scan_gate import cut_near, gate_open, kept_fraction


def test_gate():
    assert gate_open(False, None, 10.0, 120.0)
    assert not gate_open(True, 5.0, 10.0, 120.0)
    assert gate_open(True, 5.0, 200.0, 120.0)      # a hold left on too long lets scans through


def test_cut_near():
    out = cut_near([0.5, 1.19, 1.2, 3.0, float('inf'), float('nan')], 1.2)
    assert math.isinf(out[0]) and math.isinf(out[1])
    assert out[2:4] == [1.2, 3.0]
    assert math.isinf(out[4]) and math.isnan(out[5])


def test_kept_fraction():
    inf = float('inf')
    before = [0.5, 0.8, 1.0, 3.0, inf, float('nan')]
    assert abs(kept_fraction(before, cut_near(before, 1.2)) - 0.25) < 1e-9
    assert kept_fraction([inf, inf], [inf, inf]) == 1.0
    assert kept_fraction([2.0, 3.0], cut_near([2.0, 3.0], 1.2)) == 1.0
