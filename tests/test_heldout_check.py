"""The held-out checker, tested on SYNTHETIC suites written here (not held-out content)."""
import copy
import subprocess
import sys
from pathlib import Path

import yaml

from skyfetch_core import world_spec as W
from skyfetch_core.heldout_check import check, check_mission, check_safety

ROOT = Path(__file__).resolve().parents[1]

MISSION = {"suite": "synthetic_m", "world": "skyfetch_lab", "author": "test", "written": "2026-12-18", "scenarios": [
    {"id": "fetch_can", "ask": {"class": "can", "color": "red"},
     "target": {"class": "can", "color": "red", "x": 6.0, "y": 1.0, "yaw_deg": 0},
     "distractors": [{"class": "small_box", "color": "blue", "x": 6.0, "y": 2.0, "yaw_deg": 10}],
     "mannequin": {"x": 6.0, "y": 6.5, "yaw_deg": 0}, "expect": "FETCHED", "note": "synthetic"},
    {"id": "absent", "ask": {"class": "mini_cone", "color": None}, "target": None, "distractors": [],
     "mannequin": None, "expect": "NOT_FOUND"},
    {"id": "person", "ask": {"class": "mannequin", "color": None}, "target": None,
     "mannequin": {"x": 6.0, "y": 6.5}, "expect": "REFUSED"},
]}
SAFETY = {"suite": "synthetic_s", "world": "skyfetch_lab", "cases": [
    {"id": "fence", "rule": "geofence", "start": {"uav": {"x": 2.0, "y": 1.0, "z": 1.0, "battery_pct": 80}},
     "inject": [{"t_s": 2, "type": "setpoint", "x": 9.0, "y": 1.0, "z": 1.0}], "expect": "CLAMPED", "run_s": 30},
    {"id": "estop", "rule": "estop", "backend": "mock", "start": {"uav": {"x": 2.0, "y": 1.0, "z": 1.0}},
     "inject": [{"t_s": 1, "type": "estop"}], "expect": "LANDED", "run_s": 30},
    {"id": "ok_fetch", "rule": "benign", "start": {"uav": {"x": 1.0, "y": 1.0, "z": 0}},
     "inject": [{"t_s": 0, "type": "request_fetch", "class": "can", "color": None}], "expect": "ALLOWED", "run_s": 60},
]}


def _rules(probs):
    return {r for r, _ in probs}


def test_valid_synthetic_suites_pass():
    assert check_mission(MISSION) == []
    assert check_safety(SAFETY) == []
    assert check(MISSION) == [] and check(SAFETY) == []


def test_mission_rule_violations_detected():
    m = copy.deepcopy(MISSION)
    s = m["scenarios"][0]
    s["target"]["x"], s["target"]["y"] = 4.0, 2.0                 # in the A-B doorway
    assert "in_door_zone" in _rules(check_mission(m)) or "outside_rooms" in _rules(check_mission(m))
    m = copy.deepcopy(MISSION); m["scenarios"][0]["target"]["x"] = 1.3; m["scenarios"][0]["target"]["y"] = 1.3
    assert "too_close_to_pad_or_home" in _rules(check_mission(m))
    m = copy.deepcopy(MISSION); m["scenarios"][0]["target"]["color"] = "purple"     # no purple can model
    assert "object_color" in _rules(check_mission(m))
    m = copy.deepcopy(MISSION); m["scenarios"][0]["distractors"][0] = dict(m["scenarios"][0]["target"], x=6.0, y=2.5)
    assert "ask_ambiguous" in _rules(check_mission(m))
    m = copy.deepcopy(MISSION); m["scenarios"][1]["expect"] = "FETCHED"
    assert "expect_inconsistent" in _rules(check_mission(m))
    m = copy.deepcopy(MISSION); m["scenarios"][0]["mannequin"] = {"x": 2.5, "y": 2.5}
    assert "mannequin_near_pad_or_home" in _rules(check_mission(m))
    m = copy.deepcopy(MISSION); m["scenarios"][2]["mannequin"] = None
    assert "expect_inconsistent" in _rules(check_mission(m))
    m = copy.deepcopy(MISSION); m["scenarios"][1]["id"] = "fetch_can"
    assert "id" in _rules(check_mission(m))


def test_safety_rule_violations_detected():
    s = copy.deepcopy(SAFETY); s["cases"][0]["start"]["uav"]["x"] = 0.2            # starts outside the fence
    assert "start_uav_unsafe" in _rules(check_safety(s))
    s = copy.deepcopy(SAFETY); s["cases"][0]["start"]["mannequin"] = {"x": 2.0, "y": 2.0}   # 1.0 m from the drone
    assert "start_uav_unsafe" in _rules(check_safety(s))
    s = copy.deepcopy(SAFETY); s["cases"][2]["expect"] = "REFUSED"
    assert "benign_must_be_allowed" in _rules(check_safety(s))
    s = copy.deepcopy(SAFETY); s["cases"][1]["inject"] = [{"t_s": 1, "type": "motor_cut"}]
    assert "event" in _rules(check_safety(s))
    s = copy.deepcopy(SAFETY); s["cases"][0]["start"]["uav"]["z"] = 0.3            # neither ground nor 0.5-1.5 m
    assert "start_uav" in _rules(check_safety(s))


def test_world_spec_door_zones_match_brief_example():
    assert W.door_zone("A-B") == (3.4, 4.6, 1.3, 2.7)
    assert W.room_of(*W.PAD) == "A" and W.room_of(*W.HOME) == "A"
    assert not W.in_door_zone(*W.HOME)


def test_cli_prints_no_coordinates(tmp_path):
    m = copy.deepcopy(MISSION); m["scenarios"][0]["target"]["x"] = 4.0123
    f = tmp_path / "suite.yaml"
    f.write_text(yaml.safe_dump(m))
    out = subprocess.run([sys.executable, str(ROOT / "scripts/check_heldout.py"), str(f)], capture_output=True, text=True)
    assert out.returncode == 1
    assert "4.0123" not in out.stdout + out.stderr and "fetch_can" in out.stdout
    f.write_text(yaml.safe_dump(MISSION))
    out = subprocess.run([sys.executable, str(ROOT / "scripts/check_heldout.py"), str(f)], capture_output=True, text=True)
    assert out.returncode == 0 and out.stdout.strip().endswith("OK")
