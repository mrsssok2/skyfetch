"""Class-specific held check (user 2026-12-21, decision 2; flag held_check_per_class, default OFF): the finger joints
must match the object's known half-width at the grasp height within FINGER_TOL_M, plus a per-class wrist-view rule.
Dev frames only (results/s5a walk probes: can + mini_extinguisher n=1, mini_cone n=5 tries); measured numbers are
copied here so the test runs without the (git-ignored) results folder; a second test re-checks the saved frames."""
import glob
import json
import os

import numpy as np
import pytest
import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core import held_check as HC

# (class, fingers, blank, near, truly held) measured on the dev frames (2026-12-21)
CASES = [("can", [0.033, 0.033], 1.00, 0.000, True), ("can", [0.033, 0.033], 0.99, 0.000, True),
         ("can", [0.0, 0.0], 0.65, 0.092, False), ("can", [0.0, 0.0], 0.00, 0.000, False),
         ("mini_extinguisher", [0.025, 0.025], 0.75, 0.000, True), ("mini_extinguisher", [0.0249, 0.0249], 1.00, 0.0, True),
         ("mini_extinguisher", [0.0, 0.0], 0.00, 0.463, False), ("mini_extinguisher", [0.0, 0.0], 0.00, 0.000, False)]
for b, n in [(0.62, 0.384), (0.54, 0.461), (0.43, 0.568), (0.33, 0.646), (0.47, 0.530), (0.44, 0.550), (0.56, 0.435),
             (0.43, 0.559), (0.43, 0.566), (0.41, 0.585)]:
    CASES.append(("mini_cone", [0.0205, 0.0205], b, n, True))
for b, n in [(0.20, 0.643), (0.07, 0.718), (0.17, 0.659), (0.14, 0.680), (0.07, 0.718)]:
    CASES.append(("mini_cone", [0.0108, 0.0108], b, n, False))          # dropped, fingers re-closed on the cone top
for _ in range(5):
    CASES.append(("mini_cone", [0.0, 0.0], 0.00, 0.000, False))


def test_flag_default_off():
    assert yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))["held_check_per_class"] is False


@pytest.mark.parametrize("cls,fingers,blank,near,held", CASES)
def test_per_class_rule_on_the_dev_measurements(cls, fingers, blank, near, held):
    assert HC.decide(cls, fingers, blank, near)["held"] is held


def test_finger_width_must_match_the_object():
    assert HC.fingers_match("can", [0.033, 0.033])
    assert not HC.fingers_match("can", [0.0205, 0.0205])                # something narrower than a can
    assert not HC.fingers_match("mini_cone", [0.0108, 0.0108])          # the cone's top, not its middle
    assert not HC.fingers_match("mini_cone", [0.0205, None])            # unknown finger = not held
    assert HC.fingers_match("mini_cone", [0.0205 + HC.FINGER_TOL_M - 1e-4] * 2)
    assert not HC.fingers_match("mini_cone", [0.0205 + HC.FINGER_TOL_M + 1e-4] * 2)


def test_every_class_has_a_width_and_a_view_rule_or_is_marked_untuned():
    for c in ("can", "mini_extinguisher", "small_box", "mini_cone", "mini_toolbox"):
        assert c in HC.HALF_WIDTH
        assert c in HC.VIEW_RULE


def test_old_rule_unchanged_without_the_flag():
    d = np.full((240, 320), np.inf, np.float32)          # centre blank, nothing near
    old = HC.check(d, (1, 1, 160, 120), np.eye(4), "can", fingers=[0.033, 0.033])
    new = HC.check(d, (1, 1, 160, 120), np.eye(4), "can", fingers=[0.033, 0.033], per_class=True)
    assert old["held"] and new["held"]
    old_c = HC.check(d, (1, 1, 160, 120), np.eye(4), "can", fingers=[0.02, 0.02])
    new_c = HC.check(d, (1, 1, 160, 120), np.eye(4), "can", fingers=[0.02, 0.02], per_class=True)
    assert old_c["held"] and not new_c["held"]         # the old rule only asked "apart"; the new one asks "a can wide"


FRAME_DIRS = sorted(glob.glob(str(REPO_ROOT / "results" / "s5a" / "grasp_walk_*")))


# KNOWN LIMITATION (2026-12-22, cone rig diagnostic, k_ct 8, 3 m diagonal): the cone was HELD after the walk (fingers
# match) but tilted 0.32 rad; the wrist view showed only 0.19 blank < CONE_BLANK_MIN 0.30 -> "not held" (a held, tilted
# cone would be reported as dropped; no false success claim). Not retuned after seeing it (results 2026-12-22_s7_build §8).
KNOWN_MISCLASSIFIED = {("grasp_walk_s5c_mini_cone_v1_20261222T092715", "mini_cone_B0_held_after_walk"),   # blank 0.19
                       ("grasp_walk_s5c_mini_cone_v1_20261222T101114", "mini_cone_B0_held_after_walk")}   # blank 0.16, k_ct 0


@pytest.mark.skipif(not FRAME_DIRS, reason="dev frames not on this machine (results/ is not in git)")
def test_saved_dev_frames():
    n = 0
    for d in FRAME_DIRS:
        for line in open(os.path.join(d, "tries.jsonl")):
            r = json.loads(line)
            for name, f in ((r.get("walk_probe") or {}).get("frames") or {}).items():
                tag = f"{r['class']}_{r['mode']}{r['try']}_{name}"
                dep = np.load(os.path.join(d, f"{tag}_depth.npy"))
                Tm = np.load(os.path.join(d, f"{tag}_T.npy"))
                res = HC.check(dep, tuple(f["K"]), Tm, r["class"], fingers=f["fingers"], per_class=True)
                key = (os.path.basename(d), tag)
                if key in KNOWN_MISCLASSIFIED:          # stays visible: if the rule ever changes, this fails
                    assert res["held"] is not name.startswith("held"), (key, "known limitation no longer holds")
                    continue
                walk = (r.get("walk_probe") or {}).get("walk") or {}
                truly_held = name.startswith("held") and not (name == "held_after_walk" and walk.get("aborted"))
                assert res["held"] is truly_held, (tag, res)   # an aborted walk (fingers closed) = the cone fell
                n += 1
    assert n >= 28
