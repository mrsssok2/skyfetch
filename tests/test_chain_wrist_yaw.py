"""Chain with the toolbox handle yaw + re-view (flag ugv_wrist_yaw) and the class-specific held check (flag
held_check_per_class): MOCK (kinematic port; the wrist frames for the yaw are wrist_sim renders of the true pose)."""
import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core import fetch_chain as FC
from skyfetch_mock.chain import run_chain

DEV2 = yaml.safe_load(open(REPO_ROOT / "tests" / "dev" / "s5c_dev_v2.yaml"))
SC = {s["id"]: s for s in DEV2["scenarios"]}
ON = {"carry_mode": "walk", "ugv_door_crossing": True, "ugv_wrist_yaw": True, "held_check_per_class": True,
      "detector_stop_on_return": True}


def test_toolbox_chain_reads_the_handle_and_grasps_with_the_roll():
    r = run_chain(SC["d6_mini_toolbox"], overrides=ON)
    assert r["pass"], r.get("reported")
    rec = r["chain"]
    wy = rec["wrist_yaw"]
    assert wy["ok"] and wy["views"] in (1, 2) and wy["roll"] is not None
    assert rec["grasp_plan_roll"] == wy["roll"]


def test_without_the_flag_no_yaw_is_read():
    ov = dict(ON, ugv_wrist_yaw=False)
    r = run_chain(SC["d6_mini_toolbox"], overrides=ov)
    assert "wrist_yaw" not in r["chain"] and r["chain"].get("grasp_plan_roll", 0.0) == 0.0


def test_cone_chain_with_the_per_class_held_check():
    r = run_chain(SC["d5_mini_cone"], overrides=ON)
    assert r["pass"], r.get("reported")
    assert "wrist_yaw" not in r["chain"]                 # symmetric: no yaw step


def test_unknown_yaw_refuses_the_grasp(monkeypatch):
    from skyfetch_mock import chain as MC
    monkeypatch.setattr(MC.MockPort, "wrist_yaw", lambda self, cls, xy: {"ok": False, "roll": None, "views": 2,
                                                                          "why": "handle still partial"})
    r = run_chain(SC["d6_mini_toolbox"], overrides=ON)
    assert r["chain"]["result"] == "FAILED_YAW_UNKNOWN"
    assert r["reported"] != "FETCHED"


def test_yaw_classes_are_only_the_toolbox():
    assert FC.YAW_CLASSES == ("mini_toolbox",)
