"""INC-2026-12-23-10 (Gazebo dev d1, 2026-12-23): FAILED_NO_PATH_HOME while holding the can. The drone's low-obstacle
layer recorded the hexapod standing at home out to 0.51 m from home (earlier runs <= 0.38 m); the hand-off excluded
only cells <= self_exclude_m 0.45 m as "the hexapod itself", so its own body blocked the put-down pose at the carry
heading. Fix: self_exclude_m 0.60 (< 0.8 m: no object may lie closer to home, design brief)."""
import json
import math

from skyfetch_core import REPO_ROOT
from skyfetch_core import fetch_chain as FC
from skyfetch_core import grasp_topdown as T
from skyfetch_core import world_spec as W
from skyfetch_core.config import load_yaml

CFG = load_yaml("mission.yaml")
D = json.load(open(REPO_ROOT / "tests" / "data" / "d1_own_body_cells.json"))


def _handoff():
    drone = {"result": "FOUND", "target": None, "found_xy": [2.778, 2.566], "map": D["map"], "low_cells": D["low_cells"],
             "drone_xy": D["drone_xy"], "landed": True, "armed": False, "people": []}
    return FC.make_handoff(drone, {"class": "can", "color": "yellow"}, own_position=True)


def test_exclusion_below_the_object_rule():
    assert 0.51 < CFG["fetch_chain"]["self_exclude_m"] < 0.8


def test_put_down_route_at_the_carry_heading_exists():
    h = _handoff()
    g = FC.grid_from(h["map"])
    bl = FC.blocked_for_hexapod(g, h, CFG, exclude_xy=D["carry_start"], unknown_blocked=True, people=True)
    x, y, _ = T.base_pose_for(W.HOME, tuple(D["aim"]), 2.88)
    assert FC._route_d(g, bl, D["carry_start"], (x, y), CFG["ugv"]) is not None


def test_an_object_at_0_8_m_from_home_still_blocks():
    h = _handoff()
    h["low_cells"] = [[W.HOME[0] + 0.8, W.HOME[1], 0.3]]
    g = FC.grid_from(h["map"])
    bl = FC.blocked_for_hexapod(g, h, CFG, unknown_blocked=False, people=False)
    cx, cy = g.to_cell(W.HOME[0] + 0.8, W.HOME[1])
    assert bl[cy * g.w + cx]
