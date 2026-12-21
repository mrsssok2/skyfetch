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


def test_wall_time_recorded_next_to_sim_time():
    """A frozen ROS sim clock (executor stalled) must not hide or invent gaps: every send also records wall time
    (time.monotonic), and the summary reports gaps on both clocks (user 2026-12-21)."""
    s = StreamLog()
    s.nav(0.0, 14, wall=0.0)
    for k in range(10):                                   # sim clock frozen at 5.0 for 10 sends 0.05 s apart (wall)
        s.record("trajectory_setpoint", 5.0, wall=100.0 + k * 0.05)
    s.record("trajectory_setpoint", 5.5, wall=100.5)      # clock jumps: 0.5 s on the sim clock, 0.05 s on the wall
    r = s.summary()["trajectory_setpoint"]
    assert abs(r["in_offboard"]["max_gap_s"] - 0.5) < 1e-9
    assert abs(r["wall"]["max_gap_s"] - 0.05) < 1e-9 and r["wall"]["gaps_over_0.3"] == 0
    assert r["sim_clock_frozen_sends"] == 9               # sends that got the same sim stamp as the one before


def test_wall_defaults_to_monotonic():
    import time
    s = StreamLog()
    t0 = time.monotonic()
    s.record("offboard_control_mode", 1.0)
    assert t0 <= s.w["offboard_control_mode"][0] <= time.monotonic()
