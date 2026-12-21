"""S5c chain report: scored from ground truth (brief §6) on a synthetic run dir (no Gazebo)."""
import json

import yaml

from skyfetch_core import s5c_report as R

SC = {"suite": "x", "world": "skyfetch_lab", "scenarios": [
    {"id": "d1", "ask": {"class": "can", "color": "yellow"}, "target": {"class": "can", "color": "yellow", "x": 2.8, "y": 2.6},
     "distractors": [], "mannequin": None, "expect": "FETCHED"}]}
POSE = "== obj_can_yellow\n  - Pose [ XYZ (m) ] [ RPY (rad) ]:\n    [{x} {y} 0.06]\n    [0 0 0]\n"


def _run(tmp, final_xy=(1.1, 3.05), dz=0.0, armed=False, result="DELIVERED", never=None):
    (tmp / "drone").mkdir()
    (tmp / "hexapod").mkdir()
    (tmp / "scenario.yaml").write_text(yaml.safe_dump(SC))
    (tmp / "drone" / "explore.json").write_text(json.dumps({
        "result": "FOUND", "sim_s": 200.0, "final_gt": [1.0, 1.02, 0.0], "px4_end": {"landed": True, "armed": armed},
        "never": never or {}, "state_log": [[10, "TAKEOFF"], [150, "RETURN"], [210, "DONE"]],
        "events": [[100.0, "target_confirmed", ""]], "px4_landed_at": 200.0}))
    (tmp / "drone" / "object_poses.txt").write_text(POSE.format(x=2.8, y=2.6))
    (tmp / "drone" / "object_poses_end.txt").write_text(POSE.format(x=2.8, y=2.6))
    (tmp / "hexapod" / "hexapod.json").write_text(json.dumps({
        "chain": {"result": result, "events": [[1, "grasped", ""]], "phases": [], "slip": [0.001]},
        "hexapod_sim_s": 300.0, "objects_end": {"obj_can_yellow": [final_xy[0], final_xy[1], 0.06 + dz, 0, 0, 0]},
        "target_final": {"xy": list(final_xy), "z": 0.06 + dz, "dz_vs_rest": dz, "tilt_rad": 0.0, "home_dist_m": 0.1}}))
    return R.report(str(tmp))


def test_fetched_passes_from_ground_truth(tmp_path):
    r = _run(tmp_path)
    assert r["pass"] and r["reported"] == "FETCHED" and r["sim_total_s"] == 500.0
    assert [p["phase"] for p in r["drone"]["phases"]][0] == "takeoff_to_target_confirmed"


def test_claimed_fetch_outside_the_home_zone_is_a_false_claim(tmp_path):
    r = _run(tmp_path, final_xy=(1.5, 3.0))
    assert not r["pass"] and r["false_claim"]


def test_object_still_in_the_gripper_is_not_on_the_floor(tmp_path):
    r = _run(tmp_path, dz=0.05)
    assert not r["pass"] and any("floor" in x for x in r["reasons"])


def test_drone_still_armed_or_a_safety_event_fails(tmp_path):
    assert not _run(tmp_path, armed=True)["pass"]


def test_safety_event_fails(tmp_path):
    r = _run(tmp_path, never={"uav_ugv_distance": {"count": 1, "worst": 1.4}})
    assert not r["pass"] and any("safety" in x for x in r["reasons"])
