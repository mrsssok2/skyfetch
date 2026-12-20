import math

from skyfetch_core import grid as G
from skyfetch_core.slam_diag import SlamDiag, quat_yaw


def test_quat_yaw():
    for deg in (-170, -30, 0, 45, 179):
        a = math.radians(deg)
        assert abs(quat_yaw(0, 0, math.sin(a / 2), math.cos(a / 2)) - a) < 1e-9


def test_rates_and_summary_find_the_first_shift():
    d = SlamDiag(period_s=0.5, map_every_s=10.0)
    g = G.truth_grid(0.1)
    t = 0.0
    while t < 30.0:
        if d.want_tf(t):
            dx = 0.0 if t < 12.0 else 0.3                          # SLAM moves map->odom at 12 s
            yaw = 0.0 if t < 12.0 else math.radians(5)
            d.add_tf(t, ((dx, 0.0), (0, 0, math.sin(yaw / 2), math.cos(yaw / 2))))
        if d.want_map(t):
            d.add_map(t, g, (1.0, 1.0, 1.0))
        t = round(t + 0.05, 2)
    s = d.summary()
    assert s["tf_samples"] == 60 and s["tf_failed"] == 0
    assert s["maps_saved"] == 3 and [m["t"] for m in d.maps] == [0.0, 10.0, 20.0]
    assert s["first_over_0.05m_or_1deg"][0] == 12.0
    assert abs(s["max_shift_m"] - 0.3) < 1e-9 and abs(s["max_yaw_deg"] - 5.0) < 1e-6


def test_failed_lookups_are_kept():
    d = SlamDiag()
    d.add_tf(1.0, None, "frame map does not exist")
    assert d.summary() == {"tf_samples": 0, "tf_failed": 1}
