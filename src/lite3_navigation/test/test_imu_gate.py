from lite3_navigation.imu_gate import window_ok


def stream(start, end, rate):
    n = int((end - start) * rate)
    return [start + i / rate for i in range(n)]


def test_full_rate_passes():
    s = stream(0.0, 5.0, 200)
    assert window_ok(s, 5.0, hold=3.0, min_rate=180, max_gap=0.05)


def test_low_rate_fails():
    s = stream(0.0, 5.0, 100)          # 100 Hz: the dip seen while the dog sat
    assert not window_ok(s, 5.0, hold=3.0, min_rate=180, max_gap=0.05)


def test_one_long_gap_fails():
    s = [t for t in stream(0.0, 5.0, 220) if not 3.0 < t < 3.3]   # 0.3 s hole
    assert not window_ok(s, 5.0, hold=3.0, min_rate=180, max_gap=0.05)


def test_stream_that_stopped_fails():
    s = stream(0.0, 4.0, 200)          # nothing for the last second
    assert not window_ok(s, 5.0, hold=3.0, min_rate=180, max_gap=0.05)


def test_too_short_history_fails():
    s = stream(4.0, 5.0, 200)          # only 1 s seen so far
    assert not window_ok(s, 5.0, hold=3.0, min_rate=180, max_gap=0.05)
