import math

from lite3_navigation.imu_restamp import restamp_ns


def test_arrival_minus_latency():
    assert restamp_ns(10_000_000_000, 0.005, None) == 9_995_000_000


def test_stamps_never_go_backwards():
    first = restamp_ns(10_000_000_000, 0.005, None)
    # two messages arriving in the same instant (a burst): the second is nudged 1 us later
    second = restamp_ns(10_000_000_000, 0.005, first)
    assert second == first + 1000


def test_extrinsic_matches_static_mount():
    # q = (0, 0.131, 0, 0.991): base_link -> livox_frame, pitched about y
    q = (0.0, 0.131, 0.0, 0.991)
    n = math.sqrt(sum(v * v for v in q))
    x, y, z, w = (v / n for v in q)
    r00 = 1 - 2 * (y * y + z * z)
    r02 = 2 * (x * z + y * w)
    assert abs(r00 - 0.96566) < 1e-3 and abs(r02 - 0.25981) < 1e-3
