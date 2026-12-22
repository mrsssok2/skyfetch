"""Reliability pass (user 2026-12-22): every hexapod run ends with a reported result.
  * ProgressWatchdog: sim clock stalled >= sim_stall_s, no progress >= stall_s, or the wall budget -> a reason;
  * a walk without odometry ends the chain with FAILED_INFRA_NO_ODOMETRY (never walks blind);
  * s5c_hexapod.sh checks the odometry feed before the run, restarts the bridge once, then reports;
  * s5c_chain.sh: an outer timeout, and a missing hexapod result becomes FAILED_TIMEOUT."""
import json

import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core.watchdog import ProgressWatchdog


def test_watchdog_sim_stall():
    w = ProgressWatchdog(stall_s=900, sim_stall_s=120, budget_s=2700, wall0=0.0)
    w.clock(sim=10.0, wall=5.0)
    w.note("servo", wall=6.0)
    assert w.check(wall=100.0) is None
    w.clock(sim=10.0, wall=150.0)                     # sim has not moved since wall 5
    assert "sim clock" in w.check(wall=130.0)


def test_watchdog_no_progress_and_budget():
    w = ProgressWatchdog(stall_s=900, sim_stall_s=120, budget_s=2700, wall0=0.0)
    w.note("walk", wall=10.0)
    for t in range(10, 1000, 50):
        w.clock(sim=t, wall=float(t))
    r = w.check(wall=950.0)
    assert r and "no progress" in r and "walk" in r
    w2 = ProgressWatchdog(stall_s=10 ** 6, sim_stall_s=10 ** 6, budget_s=2700, wall0=0.0)
    assert "budget" in w2.check(wall=2800.0)


def test_chain_maps_a_walk_without_odometry():
    from skyfetch_mock.chain import MockPort, run_chain
    orig = MockPort.walk
    MockPort.walk = lambda self, pts, yaw, speed, door=None, guard=None: {"done": False, "aborted": False,
                                                                         "no_odometry": True}
    try:
        sc = yaml.safe_load(open(REPO_ROOT / "tests" / "dev" / "s5c_dev_v1.yaml"))["scenarios"][0]
        r = run_chain(sc, overrides={"carry_mode": "walk"})
    finally:
        MockPort.walk = orig
    assert r["chain"]["result"] == "FAILED_INFRA_NO_ODOMETRY" and r["reported"] != "FETCHED"


def test_scripts():
    hx = (REPO_ROOT / "scripts" / "s5c_hexapod.sh").read_text()
    assert "check_odom" in hx and "FAILED_INFRA_NO_ODOMETRY" in hx and "bridge_odom.pid" in hx
    ch = (REPO_ROOT / "scripts" / "s5c_chain.sh").read_text()
    assert "timeout $HEX_TIMEOUT_S" in ch and "FAILED_TIMEOUT" in ch
    py = (REPO_ROOT / "scripts" / "s5c_hexapod.py").read_text()
    assert "ProgressWatchdog" in py and "FAILED_TIMEOUT" in py and "os._exit" in py
