"""INC-2026-12-23-01 (S7 m03 x3): the yellow can was labelled small_box/yellow 3x (can/yellow 9x) at one spot; the
tracker confirmed the asked class on 3 hits -> false FOUND. INC-2026-12-23-02: the hand-off read its position from the
scoring watcher (None without a scenario target) -> hexapod TypeError, mislabelled FAILED_TIMEOUT."""
import json
import subprocess

import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core import fetch_chain as FC
from skyfetch_core.locator import TargetTracker

FLAGS = yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))


def test_flags_default_off():
    assert FLAGS["confirm_class_vote"] is False and FLAGS["handoff_own_position"] is False


def _m03_like(tr):
    for i in range(9):
        tr.add("can", "yellow", (2.05 + 0.01 * (i % 3), 6.0, 0.06))
    for i in range(3):
        tr.add("small_box", "yellow", (2.05, 6.01 + 0.01 * i, 0.03))


def test_competing_class_at_the_same_spot_blocks_confirmation():
    tr = TargetTracker(3, 0.3)
    _m03_like(tr)
    assert tr.confirmed("small_box", "yellow") is not None              # old rule: fooled
    assert tr.confirmed("small_box", "yellow", beat_ratio=1.5) is None  # 3 vs 9 of another label


def test_true_target_with_some_confusion_still_confirms():
    tr = TargetTracker(3, 0.3)
    for i in range(8):
        tr.add("small_box", "yellow", (2.0, 6.0 + 0.01 * i, 0.03))
    tr.add("can", "yellow", (2.02, 6.0, 0.06))
    tr.add("can", "yellow", (2.01, 6.02, 0.06))
    assert tr.confirmed("small_box", "yellow", beat_ratio=1.5) is not None   # 8 vs 2


def test_true_target_with_heavy_confusion_still_confirms():
    """Gazebo dev d1 (2026-12-23, share rule 0.6 rejected it): can/yellow 19, small_box/yellow 7, extinguisher 6, cone 3."""
    tr = TargetTracker(3, 0.3)
    for lab, n in ((("can", "yellow"), 19), (("small_box", "yellow"), 7), (("mini_extinguisher", None), 6),
                   (("mini_cone", None), 3)):
        for i in range(n):
            tr.add(lab[0], lab[1], (2.8 + 0.005 * (i % 5), 2.6 + 0.005 * (i % 3), 0.06))
    assert tr.confirmed("can", "yellow", beat_ratio=1.5) is not None


def test_far_detections_do_not_vote():
    tr = TargetTracker(3, 0.3)
    for i in range(3):
        tr.add("small_box", "yellow", (2.0, 6.0, 0.03))
    for i in range(20):
        tr.add("can", "yellow", (5.0, 1.0, 0.06))
    assert tr.confirmed("small_box", "yellow", beat_ratio=1.5) is not None


def _drone(result, est):
    return {"result": result, "target": None, "found_xy": est, "map": {"w": 1, "h": 1, "res": 0.1, "origin": [0, 0], "cells": [0]},
            "low_cells": [], "drone_xy": [0, 0], "landed": True, "armed": False}


def test_found_without_a_valid_position_is_not_claimed():
    for est in (None, [float("nan"), 1.0], [50.0, 1.0]):
        h = FC.make_handoff(_drone("FOUND", est), {"class": "can", "color": "red"}, own_position=True)
        assert h["result"] == "FAILED_NO_POSITION" and h["estimate"] is None, est
    h = FC.make_handoff(_drone("FOUND", [2.0, 6.0]), {"class": "can", "color": "red"}, own_position=True)
    assert h["result"] == "FOUND" and tuple(h["estimate"]) == (2.0, 6.0)


def test_chain_never_crashes_on_a_missing_position():
    class P:  # a port that must never move anything (reading its clock is fine)
        def now(self):
            return 0.0

        def __getattr__(self, k):
            raise AssertionError(f"the hexapod must not move ({k})")
    h = {"result": "FOUND", "ask": {"class": "can", "color": "red"}, "estimate": None, "map": None, "people": [],
         "drone": {"xy": [0, 0], "landed": True, "armed": False}}
    from skyfetch_core.config import load_yaml
    rec = FC.Chain(P(), load_yaml("mission.yaml")).run(h)
    assert rec["result"] == "FAILED_NO_POSITION"


def test_chain_script_labels_a_crash_by_its_cause():
    s = (REPO_ROOT / "scripts" / "s5c_chain.sh").read_text()
    assert "FAILED_CRASH" in s and '"124"' in s
    p = (REPO_ROOT / "scripts" / "s5c_hexapod.py").read_text()
    assert "FAILED_CRASH" in p and "traceback" in p
