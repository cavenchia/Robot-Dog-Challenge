from lite3_navigation.scan_gate import gate_open


def test_gate():
    assert gate_open(False, None, 10.0, 120.0)
    assert not gate_open(True, 5.0, 10.0, 120.0)
    assert gate_open(True, 5.0, 200.0, 120.0)      # a hold left on too long lets scans through
