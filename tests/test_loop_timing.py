"""IMU-gap diagnostic (user 2026-12-22): per-tick control-loop timing + detector inference intervals + sim/wall clock,
so IMU gaps can be lined up with what the node was doing."""
from skyfetch_core.loop_timing import LoopTiming


def test_slow_ticks_and_summary():
    lt = LoopTiming(slow_s=0.03)
    for i in range(100):
        lt.tick(sim_t=i * 0.05, wall_dur=0.004, state="EXPLORE_GO", what={"mission": 0.003})
    lt.tick(sim_t=5.0, wall_dur=0.4, state="RETURN", what={"mission": 0.39})
    lt.infer(sim_t0=5.1, wall_dur=0.2)
    s = lt.summary()
    assert s["ticks"] == 101 and s["slow_ticks"] == 1
    assert s["slow"][0]["state"] == "RETURN" and s["slow"][0]["wall_s"] == 0.4 and s["slow"][0]["what"]["mission"] == 0.39
    assert s["wall_s"]["max"] == 0.4 and s["infer"]["n"] == 1


def test_sim_clock_stall_detected():
    lt = LoopTiming()
    for i in range(10):
        lt.clock(wall=i * 0.05, sim=i * 0.05)
    lt.clock(wall=0.9, sim=0.5)                   # sim advanced 0.05 in 0.45 s wall: gz stalled
    s = lt.summary()
    assert s["sim_stalls"] and s["sim_stalls"][0]["wall_gap_s"] >= 0.4


def test_late_tick_starts():
    lt = LoopTiming(slow_s=0.03)
    lt.tick(1.0, 0.004, "X", start_gap=0.05, period=0.05)
    lt.tick(1.5, 0.004, "X", start_gap=0.5, period=0.05)
    assert len(lt.summary()["late_starts"]) == 1
