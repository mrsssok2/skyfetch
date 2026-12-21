"""Setpoint stream measured on OUR side at full rate (user 2026-12-21, decision 3; no PX4 logging change): PX4's log
keeps trajectory_setpoint only every 200 ms, so gaps < 0.2 s were invisible and values were on a 0.1 s grid."""
from skyfetch_core.stream_log import StreamLog


def test_gaps_only_while_in_offboard_at_full_resolution():
    s = StreamLog()
    s.nav(0.0, 4)                                     # AUTO_TAKEOFF
    s.nav(10.0, 14)                                   # OFFBOARD
    s.nav(30.0, 18)                                   # AUTO_LAND
    for k in range(600):                              # every 0.05 s to 30 s (integer steps: no float drift)
        if k not in (401, 402, 403, 404):             # one hole in offboard: 20.00 -> 20.25 s
            s.record("trajectory_setpoint", k * 0.05)
    s.record("trajectory_setpoint", 35.0)
    r = s.summary()["trajectory_setpoint"]
    assert abs(r["in_offboard"]["max_gap_s"] - 0.25) < 1e-6 and r["in_offboard"]["gaps_over_0.2"] == 1
    assert r["in_offboard"]["gaps_over_0.3"] == 0 and r["n"] == 597
    assert r["max_gap_s"] > 4.0                       # the whole stream (outside offboard) is reported separately


def test_thread_safe_appends():
    import threading
    s = StreamLog()
    s.nav(0.0, 14)
    th = [threading.Thread(target=lambda k=k: [s.record("offboard_control_mode", k * 1000 + i * 0.01) for i in range(500)])
          for k in range(4)]
    [x.start() for x in th]
    [x.join() for x in th]
    assert s.summary()["offboard_control_mode"]["n"] == 2000
