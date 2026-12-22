"""People input (user 2026-12-22; flag people_input, default OFF): the drone gets the mannequin's position from the
simulator (/skyfetch/people, ground truth, design.md §4); the hexapod gets the people in the handoff and keeps
ugv.person_keepout_m from them on its routes. The detector never removes a person (it is not used here)."""
import math

import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core import fetch_chain as FC
from skyfetch_core import grid as G
from skyfetch_core.config import load_yaml
from skyfetch_mock.chain import run_chain

CFG = load_yaml("mission.yaml")
SC = yaml.safe_load(open(REPO_ROOT / "tests" / "dev" / "s7_people_dev_v1.yaml"))["scenarios"][0]
ALL = {"carry_mode": "walk", "ugv_door_crossing": True, "ugv_wrist_yaw": True, "held_check_per_class": True,
       "detector_stop_on_return": True, "explore_until_hexapod_path": True, "ugv_unknown_blocked": True,
       "ugv_lidar_stop_guard": True, "keepout_exact_check": True, "people_input": True}


def test_flag_default_off():
    assert yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))["people_input"] is False


def test_handoff_carries_people():
    d = {"result": "FOUND", "target": {"estimate_xy": [5.3, 2.9]}, "map": {}, "drone_xy": [1, 1], "landed": True,
         "armed": False, "people": [[7.0, 5.0]]}
    assert FC.make_handoff(d, {"class": "small_box", "color": "purple"})["people"] == [[7.0, 5.0]]


def test_person_disc_blocks_the_hexapod_route():
    g = G.Grid(84, 84, 0.1, origin=(-0.2, -0.2), fill=G.FREE)
    h = {"drone": {"xy": [1.0, 1.0]}, "low_cells": [], "people": [[4.0, 4.0]]}
    b_off = FC.blocked_for_hexapod(g, h, CFG)
    b_on = FC.blocked_for_hexapod(g, h, CFG, people=True)
    k = g.to_cell(4.3, 4.0)
    assert not b_off[k[1] * g.w + k[0]] and b_on[k[1] * g.w + k[0]]
    pts = FC._route(g, b_on, (2.0, 4.0), (6.0, 4.0))
    for a, c in zip(pts, pts[1:]):
        for i in range(51):
            x, y = a[0] + (c[0] - a[0]) * i / 50, a[1] + (c[1] - a[1]) * i / 50
            assert math.hypot(x - 4.0, y - 4.0) >= CFG["ugv"]["person_keepout_m"] - 0.1


def test_people_dev_scenario_mock_passes_with_everything_on():
    r = run_chain(SC, overrides=ALL)
    assert r["pass"], (r["reported"], r.get("reasons"))
    assert not r["never"]


def test_hexapod_keeps_away_from_the_person_in_the_mock():
    r = run_chain(SC, overrides=ALL)
    assert r["min_person_gap_m"] >= CFG["ugv"]["person_keepout_m"] - 0.34 - 0.1    # centre >= keepout -> footprint gap
