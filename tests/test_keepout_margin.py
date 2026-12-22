"""INC-2026-12-22-02 (d5 run 050236): uav_ugv 1.486 m < 1.5. The explorer's goal was 1.611 m from the hexapod
stand-in (planner keep-out 1.5 + 0.15 applied on 0.1 m cells) and the drone overshot 0.117 m. Fix (user 2026-12-22):
  (a) planner margin around people and the hexapod 0.30 m (config/safety.yaml keepout.planner_margin_m, pinned);
  (b) flag keepout_exact_check: every carrot setpoint AND the straight segment from the current position to it is
      checked at the exact distance 1.5 + margin; the planner's discs get one extra grid cell (rounding allowance).
The 1.5 m rule itself is unchanged."""
import math

import pytest
import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core import world_spec as W
from skyfetch_core.config import safety
from skyfetch_core.safety import PASS, REJECT, SafetyFilter, UavState

S = safety()
M = S["keepout"]["planner_margin_m"]
SF = SafetyFilter(S)
UGV = (1.0, 3.0)


def test_margin_pinned_and_flag_default_off():
    assert M >= 0.30
    assert yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))["keepout_exact_check"] is False
    assert S["uav_ugv"]["min_horizontal_m"] == 1.5 and S["people"]["min_horizontal_m"] == 1.5


def air(x, y):
    return UavState(x, y, 1.0, armed=True, landed=False)


def test_the_incident_setpoint_is_rejected_with_the_margin_and_passed_without():
    st, sp = air(1.45, 1.30), (1.40, 1.44, 1.0)                     # 1.611 m from the stand-in (run 050236)
    assert SF.filter_setpoint(st, sp, (), UGV).action == PASS
    assert SF.filter_setpoint(st, sp, (), UGV, margin=M).action == REJECT


def test_segment_through_the_band_is_rejected_even_if_both_ends_are_outside():
    st = air(0.0, 1.35)
    sp = (2.0, 1.35, 1.0)                    # both ends 1.93 m from (1, 3); the middle 1.65 m
    assert math.hypot(st.x - 1.0, st.y - 3.0) > 1.5 + M and math.hypot(sp[0] - 1.0, sp[1] - 3.0) > 1.5 + M
    d_mid = min(math.hypot(0.0 + 2.0 * k / 100 - 1.0, 1.35 - 3.0) for k in range(101))
    assert 1.5 < d_mid < 1.5 + M
    assert SF.filter_setpoint(st, sp, (), UGV, margin=M).action == REJECT
    assert SF.filter_setpoint(st, sp, (), UGV).action == PASS          # 1.95 m > 1.5: the old check passes it


def test_people_get_the_same_margin():
    p = (5.0, 5.0)
    st = air(5.0, 7.0)
    assert SF.filter_setpoint(st, (5.0, 6.7, 1.0), (p,), None).action == PASS          # 1.7 m
    assert SF.filter_setpoint(st, (5.0, 6.7, 1.0), (p,), None, margin=M).action == REJECT


def test_external_goto_keeps_the_exact_1_5_rule_by_default():
    assert SF.filter_setpoint(air(5.0, 7.5), (5.0, 6.6, 1.0), ((5.0, 5.0),), None).action == PASS   # 1.6 m


def test_planner_discs_use_the_margin_and_the_rounding_cell():
    from skyfetch_mock.sim import MockSim
    sim = MockSim([], overrides={"keepout_exact_check": True})
    m = sim.mission
    m.ugv_xy = UGV
    m.people = [(5.0, 5.0)]
    r = {round(r_, 3) for *_, r_ in m._discs()}
    assert r == {round(1.5 + M + m.map.res, 3)}
    sim2 = MockSim([], overrides={})
    sim2.mission.ugv_xy = UGV
    assert {round(r_, 3) for *_, r_ in sim2.mission._discs()} == {round(1.5 + M, 3)}


def test_flight_carrots_never_enter_the_band_with_the_flag():
    """Mock flight towards a goal just outside the hexapod's planner disc: every carrot sent stays >= 1.5 + margin."""
    from skyfetch_mock.sim import MockSim
    sim = MockSim([], uav_xy=W.PAD, overrides={"keepout_exact_check": True}, known_map=True)
    m = sim.mission
    sim.step()
    m.takeoff()
    sim.run_until(lambda: m.state == "HOLD", 60)
    sent = []
    orig = sim.px4.trajectory_setpoint if hasattr(sim.px4, "trajectory_setpoint") else None
    assert orig is not None

    def rec(t, *a, **k):
        sent.append(k.get("position") if k.get("position") is not None else (a[0] if a else None))
        return orig(t, *a, **k)
    sim.px4.trajectory_setpoint = rec
    m.goto((2.4, 1.6, 1.0))
    sim.run_until(lambda: m.state == "HOLD", 120)
    pts = [p for p in sent if p is not None]
    assert pts
    d = min(math.hypot(p[1] - W.HOME[0], p[0] - W.HOME[1]) for p in pts)     # PX4 NED: (north, east) = (y, x)
    assert d >= 1.5 + M - 1e-6, d
