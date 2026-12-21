"""S5c phase-split fetch chain (flag ugv_fetch_chain, default off; user-approved plan 2026-12-21, design.md §12.18).
MOCK only: drone phase (mission without a ground robot, the hexapod standing at home) -> handoff -> hexapod phase
(skyfetch_core.fetch_chain on a kinematic port) -> scored from the mock's ground truth."""
import math
from pathlib import Path

import pytest
import yaml

from skyfetch_core import fetch_chain as FC
from skyfetch_mock.chain import run_chain

ROOT = Path(__file__).resolve().parents[1]
DEV = yaml.safe_load((ROOT / "tests/dev/s5c_dev_v1.yaml").read_text())["scenarios"]
BY_ID = {s["id"]: s for s in DEV}


def test_flag_default_off():
    assert yaml.safe_load((ROOT / "config/flags.yaml").read_text())["ugv_fetch_chain"] is False


def test_dev_positions_pass_the_placement_checker():
    from skyfetch_core.heldout_check import check_mission
    assert check_mission(yaml.safe_load((ROOT / "tests/dev/s5c_dev_v1.yaml").read_text())) == []


@pytest.mark.parametrize("sid", list(BY_ID))
def test_mock_chain_reaches_the_expected_outcome(sid):
    sc = BY_ID[sid]
    r = run_chain(sc)
    assert r["pass"], (sid, r["reasons"], r["chain"].get("why"))
    assert r["reported"] == sc["expect"] and not r["false_claim"]
    assert not r["never"], r["never"]                         # incl. uav_ugv while the drone is armed
    if sc["expect"] == "FETCHED":
        assert r["putdown_err_m"] <= 0.3
        names = [p["phase"] for p in r["chain"]["phases"]]
        assert names == ["nav_out", "servo", "grasp", "carry", "held_check", "put_down"]   # per-phase timing recorded
        assert all(p["sim_s"] > 0 for p in r["chain"]["phases"] if p["phase"] != "held_check")   # mock look: 0 s
    else:
        assert r["picked"] == [] and r["hexapod_sim_s"] == 0.0   # REFUSED: the hexapod never moved, nothing picked


def test_the_hexapod_never_moves_while_the_drone_is_not_landed_and_disarmed():
    for bad in ({"landed": False, "armed": True}, {"landed": True, "armed": True}):
        r = run_chain(BY_ID["d1_can"], drone_override=bad)
        assert r["chain"]["result"] == "FAILED_UAV_NOT_LANDED"
        assert r["hexapod_sim_s"] == 0.0 and r["picked"] == []
        assert r["reported"] != "FETCHED"


def test_a_drop_while_carrying_is_detected_by_the_fingers_and_never_claimed():
    r = run_chain(BY_ID["d1_can"], drop_after_steps=5, overrides={"carry_mode": "teleport"})
    assert r["chain"]["result"] == "FAILED_DROPPED"
    assert r["reported"] != "FETCHED" and not r["false_claim"]
    assert ("drop_detected" in [e[1] for e in r["chain"]["events"]])


def test_slip_is_recorded_after_every_carry_step():
    r = run_chain(BY_ID["d1_can"], overrides={"carry_mode": "teleport"})
    c = r["chain"]
    n_carry = len(FC.steps([tuple(p) for p in c["routes"]["carry"]["pts"]], 0.01))   # mission.yaml step_carry_m
    assert len(c["slip"]) >= n_carry and max(c["slip"]) == 0.0                     # kinematic mock: no slip


def test_routes_keep_away_from_the_distractor_the_drone_recorded():
    sc = BY_ID["d3_small_box_can_distractor"]
    r = run_chain(sc)
    can = (2.8, 2.6)
    for key in ("out", "carry"):
        pts = [tuple(p) for p in r["chain"]["routes"][key]["pts"]]
        d = min(math.hypot(x - can[0], y - can[1]) for x, y in FC.steps(pts, 0.01))
        assert d >= 0.39 - 0.05, (key, d)                     # low_keepout_m, one map cell of rounding
    assert r["min_obj_gap_m"] > 0.0                           # footprint never over the can


def test_the_handoff_carries_no_ground_truth():
    drone = {"result": "FOUND", "target": {"true_xy": [1, 2], "estimate_xy": [1.1, 2.0], "error_m": 0.1},
             "map": {"w": 1, "h": 1, "res": 0.1, "origin": [0, 0], "cells": [0]}, "drone_xy": [1, 1],
             "landed": True, "armed": False, "final_gt": [1, 1, 0]}
    h = FC.make_handoff(drone, {"class": "can", "color": "yellow"})
    flat = repr(h)
    assert "true_xy" not in flat and "error_m" not in flat and "final_gt" not in flat
    assert h["estimate"] == [1.1, 2.0]


def test_steps_and_yaw_steps_never_exceed_the_step():
    pts = [(0.0, 0.0), (1.0, 0.0), (1.0, 0.37)]
    s = FC.steps(pts, 0.05)
    prev = pts[0]
    for p in s:
        assert math.dist(prev, p) <= 0.05 + 1e-9
        prev = p
    assert s[-1] == pts[-1]
    ys = FC.yaw_steps(3.0, -3.0, 0.05)                        # across +-pi: the short way (0.28 rad)
    assert len(ys) == math.ceil((2 * math.pi - 6.0) / 0.05) and abs(ys[-1] - -3.0) < 1e-9


def test_the_hexapod_seen_at_home_by_the_drone_does_not_block_its_own_route():
    from skyfetch_core.config import load_yaml
    from skyfetch_core import grid as G
    cfg = load_yaml("mission.yaml")
    g = G.Grid(84, 84, 0.1, (-0.2, -0.2), fill=G.FREE)
    h = {"drone": {"xy": [1.0, 1.0]}, "low_cells": [[1.05, 3.05, 0.2], [0.85, 2.95, 0.2], [2.0, 2.0, 0.1]]}
    b = FC.blocked_for_hexapod(g, h, cfg)
    ix, iy = g.to_cell(1.0, 3.0)
    assert not b[iy * g.w + ix]                               # home stays passable
    jx, jy = g.to_cell(2.0, 2.0)
    assert b[jy * g.w + jx]                                   # a real low object still blocks


# ---- design.md §12.19: walking carry + FETCHED only on the robot's own evidence (wrist camera), tests first ----------
def test_walking_carry_fetches_and_the_claim_rests_on_both_wrist_checks():
    r = run_chain(BY_ID["d1_can"], overrides={"carry_mode": "walk"})
    assert r["pass"] and r["reported"] == "FETCHED"
    ev = [e[1] for e in r["chain"]["events"]]
    assert "held_confirmed" in ev and "put_down_confirmed" in ev
    assert ev.index("held_confirmed") < ev.index("put_down") < ev.index("put_down_confirmed")
    assert r["chain"]["walk"]["max_cmd_speed"] <= 0.08 + 1e-9                 # safety.yaml ugv_carry_max_mps


def test_a_drop_during_the_walk_is_caught_by_the_wrist_look_before_the_put_down():
    r = run_chain(BY_ID["d1_can"], overrides={"carry_mode": "walk"}, port_kw={"drop_after_steps": 5, "fingers_lie": True})
    assert r["chain"]["result"] == "FAILED_DROPPED" and r["reported"] != "FETCHED"
    assert "put_down" not in [e[1] for e in r["chain"]["events"]]


def test_no_fetched_claim_when_the_object_is_not_seen_after_the_put_down():
    r = run_chain(BY_ID["d1_can"], overrides={"carry_mode": "walk"}, port_kw={"knock_on_release": 0.10})
    assert r["chain"]["result"] == "FAILED_UNCONFIRMED" and r["reported"] != "FETCHED"


def test_a_held_check_that_cannot_confirm_never_becomes_a_claim():
    r = run_chain(BY_ID["d1_can"], overrides={"carry_mode": "walk"}, port_kw={"blind_wrist": True})
    assert r["reported"] != "FETCHED" and r["chain"]["result"] in ("FAILED_DROPPED", "FAILED_UNCONFIRMED")
