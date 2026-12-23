"""INC-2026-12-23-04 (S7 m05): SEARCH_INCOMPLETE gave no reason. Flag search_blocked_reason: each unreached room
lists why its doors are unusable; the margins are read from safety.yaml and never shrunk."""
import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core import search_reason as R
from skyfetch_core.config import load_yaml, safety

S, U = safety(), load_yaml("mission.yaml")["uav"]
FLAGS = yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))


def test_flag_default_off_and_margin_unchanged():
    assert FLAGS["search_blocked_reason"] is False
    assert S["people"]["min_horizontal_m"] + S["keepout"]["planner_margin_m"] == 1.8


def test_person_and_hexapod_margins_explain_blocked_rooms():
    # synthetic geometry (not a held-out case): hexapod at home, a person in room C near both of its doors
    r = R.explain(["C", "D"], people=[(6.5, 6.5)], ugv_xy=(1.0, 3.0), scfg=S, ucfg=U)
    c, d = " ".join(r["C"]), " ".join(r["D"])
    assert "door B-C: approach / exit point" in c and "person" in c and "1.80 m planning margin" in c
    assert "door C-D" in c and "person" in c
    assert "door D-A: centre 1.41 m from the hexapod (< 1.50 m limit): never crossable" in d


def test_open_door_says_so():
    r = R.explain(["B"], people=[], ugv_xy=None, scfg=S, ucfg=U, found_doors={"A-B", "B-C"})
    assert r["B"] == ["door A-B: no blocking margin found", "door B-C: no blocking margin found"]
    r = R.explain(["B"], people=[], ugv_xy=None, scfg=S, ucfg=U, found_doors={"A-B"})
    assert "door B-C: not found on the drone's map" in r["B"]


def test_mission_records_the_reasons():
    from skyfetch_mock.sim import MockSim
    sim = MockSim([], known_map=False, overrides={"search_blocked_reason": True})
    m = sim.mission
    m.people, m.ugv_xy = [(6.5, 6.5)], (1.0, 3.0)
    m.search_status = lambda: (False, ["C", "D"], 10)
    m.ask = {"class": "can", "color": "red"}
    m._end_search("NOT_FOUND", "no reachable goal")
    assert m.result == "SEARCH_INCOMPLETE" and set(m.search_reasons) == {"C", "D"}
    ev = [e for e in m.events if e[1] == "search_incomplete"][0][2]
    assert "why=no reachable goal" in ev and "D-A" in ev
