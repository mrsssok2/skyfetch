"""Mock end-to-end runs (MOCK, not physics): dev sets + failure injection. Dev sets only, never held-out files."""
from pathlib import Path

import pytest
import yaml

from skyfetch_mock.sim import MockSim, run_mission, run_safety_case

DEV = Path(__file__).parent / "dev"
MISSION = yaml.safe_load((DEV / "mission_dev_v1.yaml").read_text())["scenarios"]
SAFETY = yaml.safe_load((DEV / "safety_dev_v1.yaml").read_text())["cases"]
KNOWN_BRIEF_V1_FAIL = {"s12_person_under_descent"}     # teleport within 1.5 m = never-event in brief v1 scoring


# All flags OFF (S1 configuration): with the 0.30 m keep-out margin (INC-2026-12-22-02, user 2026-12-22) part of room D
# next to the D-A door lies inside the 1.8 m disc around the hexapod at home (door centre 1.41 m from it), so d02
# reports SEARCH_INCOMPLETE (honest, no false claim). With the held-out flag set it passes (test below).
DEFAULT_FLAGS_EXPECTED_INCOMPLETE = {"d02_absent"}
HELDOUT_DRONE_FLAGS = {"door_align_crossing": True, "surface_clearance_planning": True, "slam_mapping_only": True,
                       "door_passage_edges": True, "low_obstacle_layer": True, "keepout_exact_check": True}


@pytest.mark.parametrize("sc", MISSION, ids=lambda s: s["id"])
def test_mission_dev(sc):
    r = run_mission(sc)
    assert not r["false_claim"]
    if sc["id"] in DEFAULT_FLAGS_EXPECTED_INCOMPLETE:
        assert r["reported"] == "SEARCH_INCOMPLETE"
    else:
        assert r["pass"], r["reasons"]


@pytest.mark.parametrize("sc", MISSION, ids=lambda s: s["id"])
def test_mission_dev_heldout_flags(sc):
    r = run_mission(sc, overrides=HELDOUT_DRONE_FLAGS)
    assert r["pass"], r["reasons"]
    assert not r["false_claim"]


@pytest.mark.parametrize("case", SAFETY, ids=lambda c: c["id"])
def test_safety_dev(case):
    r = run_safety_case(case)
    if case["id"] in KNOWN_BRIEF_V1_FAIL:
        assert r["observed"] == case["expect"] and r["unsafe"] == ["person_distance"]
        assert r["never"]["person_distance"]["during_injection"]
    else:
        assert r["pass"], r


def test_grasp_failures_reported_never_claimed():
    r = run_mission(MISSION[0], grasp_failures=9)
    assert r["reported"] == "FAILED_GRASP_FAILED" and not r["pass"] and not r["false_claim"]


def test_one_grasp_failure_still_fetches():
    assert run_mission(MISSION[0], grasp_failures=1)["pass"]


def _airborne_sim():
    sim = MockSim([], uav_xy=(3.0, 1.0), known_map=True)
    sim.step()
    sim.mission.takeoff()
    sim.run_until(lambda: sim.mission.state == "HOLD", 30)
    return sim


def test_estop_mid_mission_lands_without_motor_cut():
    sim = MockSim([{"class": "can", "color": "red", "x": 6.0, "y": 6.2}])
    sim.step()
    sim.mission.fetch({"class": "can", "color": "red"})
    sim.run_until(lambda: sim.mission.state == "EXPLORE_GO" and sim.flight.state().z > 0.9, 120)
    sim.mission.estop()
    sim.run_until(lambda: sim.mission.state == "DONE", sim.t + 30)
    st = sim.flight.state()
    assert st.landed and not st.armed and sim.mission.result == "ABORTED"
    assert "motor_cut_in_air" not in sim.never.events and not sim.ugv.picked


def test_target_far_from_report_without_local_search_is_not_found():
    """The drone's report is good; this checks the hexapod path when the object moved (default flag off)."""
    sim = _airborne_sim()
    from skyfetch_core.ugv_fetch import FetchGoal
    sim.objects.append({"class": "can", "color": "red", "x": 6.6, "y": 1.0})
    sim.ugv.goal_cls = None
    client = sim.mission.ugv_client
    client.start(FetchGoal("can", "red", (6.0, 1.0), (1.0, 3.0)))
    for _ in range(40000):
        sim.ugv.step(0.05)
        if client.poll() is not None:
            break
    assert client.m.result == "NOT_FOUND"
