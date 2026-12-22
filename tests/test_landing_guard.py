"""INC-2026-12-22-12 (d3 touchdown 0.364 m/s, PX4's height estimate wrong in the last 0.4 m). Independent guard
(user 2026-12-22, flag landing_rate_guard): below landing.guard_alt_m, if the VISION-measured descent rate exceeds
landing.guard_descent_mps, stop the descent (hold, no climb) and re-approach (land again once the measured rate is
settled for guard_hold_s). It never relaxes any rule."""
import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core.config import safety
from skyfetch_mock.sim import MockSim

S = safety()["landing"]


def test_flag_and_thresholds():
    assert yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))["landing_rate_guard"] is False
    assert S["guard_alt_m"] >= 0.5 and S["guard_descent_mps"] <= 0.25 and S["guard_hold_s"] >= 2.0
    assert S["touchdown_max_mps"] == 0.3


def landing_sim(flag=True):
    sim = MockSim([], known_map=True, overrides={"landing_rate_guard": flag})
    m = sim.mission
    sim.step()
    m.takeoff()
    sim.run_until(lambda: m.state == "HOLD", 60)
    m.land()
    return sim, m


def test_fast_measured_descent_low_down_holds_then_lands_again():
    sim, m = landing_sim()
    sim.run_until(lambda: sim.flight.state().z < 0.45, sim.t + 30)
    sim.vision_override = (0.4, -0.35)                      # vision: 0.4 m up, falling at 0.35 m/s
    sim.step()
    assert any(e[1] == "landing_guard" for e in m.events) and m.state == "LAND_HOLD"
    z_hold = sim.flight.state().z
    sim.vision_override = None
    sim.run_until(lambda: False, sim.t + 1.0)
    assert sim.flight.state().z >= z_hold - 0.06               # descent stopped, no climb beyond the hold point
    assert sim.flight.state().z <= z_hold + 0.02
    sim.run_until(lambda: sim.flight.state().landed and not sim.flight.state().armed, sim.t + 60)
    assert sim.flight.state().landed and m.state in ("DONE", "LANDING")
    assert any(e[1] == "landing_guard_reland" for e in m.events)


def test_fast_descent_high_up_or_slow_low_down_does_nothing():
    sim, m = landing_sim()
    sim.vision_override = (0.8, -0.35)                      # above guard_alt_m
    sim.step()
    sim.vision_override = (0.3, -0.15)                      # low but slow
    sim.step()
    assert not any(e[1] == "landing_guard" for e in m.events)


def test_flag_off_unchanged():
    sim, m = landing_sim(flag=False)
    sim.run_until(lambda: sim.flight.state().z < 0.45, sim.t + 30)
    sim.vision_override = (0.4, -0.35)
    sim.step()
    assert not any(e[1] == "landing_guard" for e in m.events)
