"""INC-2026-12-22-07 (Gazebo dev safety s10): a person moved 1.28 m from the pad 1 s before a takeoff request; the
people input lagged ~1 s so the takeoff was not refused; the drone rose 0.21 m within 1.28 m of the person, and the
never-monitor missed it (it trusted PX4's landed flag). Fix (user 2026-12-22):
  (a) fresher people input + the harness confirms each person move has been seen (people_gt / case_mode, Gazebo);
  (b) takeoff needs a people input younger than people.input_max_age_s (waits up to input_wait_s, then refuses),
      and during the climb a person within pad_clear_m of the drone means: land at once;
  (c) the never-monitor uses the true height above the floor (ground truth), not PX4's landed flag."""
from skyfetch_core.config import safety
from skyfetch_core.scoring import NeverMonitor
from skyfetch_mock.sim import MockSim
from skyfetch_core import world_spec as W

S = safety()


def test_thresholds_pinned():
    assert S["people"]["input_max_age_s"] <= 0.2
    assert S["people"]["input_wait_s"] <= 2.0


# ---- (c) ------------------------------------------------------------------------------------------------------------
def test_low_hop_near_a_person_is_a_never_event_even_if_px4_says_landed():
    n = NeverMonitor(S)
    n.update(10.0, (1.0, 1.0, 0.21), 0.0, armed=True, landed=True, people=[(2.0, 1.8)], ugv_xy=None, height=0.21)
    assert "person_distance" in n.events


def test_on_the_floor_is_not_airborne():
    n = NeverMonitor(S)
    n.update(10.0, (1.0, 1.0, 0.27), 0.0, armed=True, landed=False, people=[(2.0, 1.8)], ugv_xy=None, height=0.01)
    assert "person_distance" not in n.events


def test_motor_stop_counts_by_height():
    n = NeverMonitor(S)
    n.update(1.0, (3.0, 3.0, 1.0), 0.0, armed=True, landed=True, people=[], ugv_xy=None, height=0.5)
    n.update(1.1, (3.0, 3.0, 1.0), 0.0, armed=False, landed=True, people=[], ugv_xy=None, height=0.5)
    assert "motor_cut_in_air" in n.events


# ---- (b) ------------------------------------------------------------------------------------------------------------
def sim_on_pad(people):
    sim = MockSim([], tuple(people[0]) if people else None, known_map=True)
    sim.step()
    return sim


def test_takeoff_waits_for_a_fresh_input_then_refuses_if_none():
    sim = sim_on_pad([(5.0, 5.0)])
    m = sim.mission
    m.people_age = 5.0                                    # stale input (the node sets this; the mock is always fresh)
    sim.people_age_fixed = 5.0
    m.takeoff()
    assert m.state != "TAKEOFF"
    sim.run_until(lambda: False, sim.t + S["people"]["input_wait_s"] + 0.5)
    assert ("refuse" in [e[1] for e in m.events]) and m.state != "TAKEOFF"
    assert sim.flight.state().landed


def test_takeoff_goes_once_the_input_is_fresh_and_far():
    sim = sim_on_pad([(5.0, 5.0)])
    m = sim.mission
    sim.people_age_fixed = 5.0
    m.takeoff()
    sim.run_until(lambda: False, sim.t + 0.5)
    sim.people_age_fixed = 0.05
    sim.run_until(lambda: m.state in ("TAKEOFF", "HOLD"), sim.t + 2.0)
    assert m.state in ("TAKEOFF", "HOLD")


def test_fresh_input_with_a_person_near_the_pad_refuses():
    sim = sim_on_pad([(2.0, 1.8)])                        # 1.28 m from the pad (s10)
    m = sim.mission
    sim.people_age_fixed = 0.05
    assert m.takeoff() is False or m.state != "TAKEOFF"
    sim.run_until(lambda: False, sim.t + 1.0)
    assert any(e[1] == "refuse" and e[2] == "people" for e in m.events)


def test_person_appearing_during_the_climb_means_land_at_once():
    sim = sim_on_pad([(6.0, 6.0)])
    m = sim.mission
    m.takeoff()
    sim.run_until(lambda: sim.flight.state().z > 0.2, sim.t + 10)
    assert m.state == "TAKEOFF"
    sim.people = [(2.0, 1.8)]
    sim.run_until(lambda: False, sim.t + 0.2)
    assert any(e[1] == "land" and e[2] == "people_near_climb" for e in m.events)
    assert m.state == "EMERGENCY_LAND"
    assert not any(e[1] == "move_away" for e in m.events)
