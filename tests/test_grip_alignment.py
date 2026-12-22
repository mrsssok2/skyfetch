"""INC-2026-12-22-14 (d3 small-box drops at the A-B doorway; diagnostic run d3diag_..._1): the small box was grasped
at wrist roll 0 although it sat ~42 deg to the gripper (scenario yaw 0, carry heading -132 deg): the pads closed on
two vertical EDGES (fingers 0.0353 m each = half the 5 cm box's diagonal 0.0354) and the edge grip slipped off while
walking. Fix (user 2026-12-22): flag wrist_yaw_square - the wrist-camera yaw step for the small box too (square,
90 deg period); flag grip_width_regrasp - after the lift the fingers must match the object's width, else release and
grasp again (fresh servo + yaw) within max_grasp_tries."""
import math

import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core import fetch_chain as FC
from skyfetch_core import held_check as HC
from skyfetch_core import toolbox_yaw as TY

FLAGS = yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))
DEV = yaml.safe_load(open(REPO_ROOT / "tests" / "dev" / "s5c_dev_v1.yaml"))["scenarios"]
D3 = [s for s in DEV if s["id"].startswith("d3")][0]
ON = {"carry_mode": "walk", "ugv_door_crossing": True, "ugv_wrist_yaw": True, "held_check_per_class": True,
      "held_check_fingers_first": True, "wrist_yaw_square": True, "grip_width_regrasp": True}


def test_flags_default_off():
    assert FLAGS["wrist_yaw_square"] is False and FLAGS["grip_width_regrasp"] is False


def test_edge_grip_is_a_width_mismatch():
    diag_half = 0.05 * math.sqrt(2) / 2
    assert not HC.fingers_match("small_box", [diag_half, diag_half])
    assert HC.fingers_match("small_box", [0.025, 0.025])


def test_yaw_classes_with_the_flag():
    assert "small_box" in FC.yaw_classes({"wrist_yaw_square": True}) and "mini_toolbox" in FC.yaw_classes({})
    assert "small_box" not in FC.yaw_classes({"wrist_yaw_square": False})


def test_review_pose_missing_for_a_class_is_no_review_not_a_crash():
    assert TY.review_q("small_box", (-0.25, 0.0)) is None


def test_best_roll_aligns_the_pads_with_the_box_faces():
    """Box at 42 deg: the closing axis must be (anti)parallel to a face normal (period 90 deg)."""
    from skyfetch_core import grasp_topdown as T
    import numpy as np
    zone = T.zone("small_box")
    y = math.radians(42)
    roll = TY.best_roll("small_box", zone, y)
    a, _ = T.load()
    q = np.array(T.plan("small_box", zone, roll=roll)["waypoints"][T.plan("small_box", zone, roll=roll)["i_grasp"]], float)
    f = TY.finger_axis_xy(a, q)
    ang = math.degrees(math.atan2(f[1], f[0]) - y) % 90
    assert min(ang, 90 - ang) <= 2.0


def test_chain_small_box_reads_yaw_and_regrasps_on_an_edge_grip(monkeypatch):
    from skyfetch_mock import chain as MC
    calls = {"n": 0}
    orig = MC.MockPort.fingers

    def fingers(self):
        f = orig(self)
        if self.held is not None and calls["n"] == 0:          # first grasp: an edge grip
            calls["n"] += 1
            return [0.0354, 0.0354]
        return f
    monkeypatch.setattr(MC.MockPort, "fingers", fingers)
    r = MC.run_chain(D3, overrides=ON)
    ev = [e[1] for e in r["chain"]["events"]]
    assert "grip_width_mismatch" in ev and r["chain"]["result"] == "DELIVERED", (ev, r["chain"]["result"])
    assert "wrist_yaw" in r["chain"]


def test_flags_off_unchanged():
    from skyfetch_mock.chain import run_chain
    off = dict(ON, wrist_yaw_square=False, grip_width_regrasp=False)
    r = run_chain(D3, overrides=off)
    assert "wrist_yaw" not in r["chain"] and r["chain"]["result"] == "DELIVERED"
