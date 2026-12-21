"""S5b: gurdy3's wrist-camera visual servo for OUR top-down grasp (flag ugv_visual_servo; user-approved plan 2026-12-21).

gurdy_core.visual_servo / vision.object3d / low_obstacles are unchanged copies of gurdy3 10c0ea8 (third_party/gurdy_core,
docs/provenance.md). Two things differ for us and are set here, not in the copies:
  - the grasp-zone target: gurdy3's CLASS_INFO zones are its SIDE-grasp zones (0.35 m behind base_link for round
    objects); ours are the top-down zones of skyfetch_core.grasp_topdown (can 0.2525, extinguisher 0.2225 m);
  - the view pose: gurdy3's servo_view / servo_view_far see our closer zones cut / not at all, so each class gets a
    view pose searched on synthetic wrist frames (object detected at the zone +- 7 cm in 8 directions, fully in view
    within +- 2 cm), kept LIMIT_MARGIN inside every joint limit.
The rig is the S5a Gazebo runner (or a test double): wrist_view() -> (depth, K, T_base_opt), step(dx, dy), now().
"""
from __future__ import annotations

import sys
from pathlib import Path

from skyfetch_core import grasp_topdown as T

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "third_party" / "gurdy_core"))
from gurdy_core import visual_servo as V  # noqa: E402

LIMIT_MARGIN = 0.05            # rad inside every joint limit
VIEW_Q = {"can": [0.0, 2.15, -2.05, -1.2, 0.0], "mini_extinguisher": [0.0, 2.25, -2.2, -1.2, 0.0],
          # S7 readiness (2026-12-21): same search; 373 poses pass, this one has passing neighbours on every axis and
          # max estimate error 1.9 mm (gurdy3's servo_view also passes but with 17 mm)
          "small_box": [0.0, 1.9, -2.0, -1.2, 0.0],
          # mini_cone (2026-12-21, scripts/view_pose_search.py, grasp height 0.065): 21 poses pass, on a diagonal band
          # (shoulder + elbow together), so no pose has all 6 axis neighbours passing; this one has 2 axis + 2 diagonal
          # neighbours passing, max estimate error 2.7 mm
          "mini_cone": [0.0, 2.15, -2.2, -1.2, 0.0],
          # mini_toolbox (2026-12-21, scripts/view_pose_search.py mini_toolbox servo_rule): the full-view-at-7-cm rule
          # passes no pose (the 12 cm body 7 cm off is cut by the border); with the rule of this docstring + the handle
          # yaw within 3 deg at 12 yaws, 145 poses pass; this one has 5 of 6 axis neighbours passing, max error 2.9 mm
          "mini_toolbox": [0.0, 1.95, -2.1, -1.2, 0.0]}


def view_q(cls: str) -> list:
    return list(VIEW_Q[cls])


def _class_info(cls: str):
    shape, rprior, h, _zone = V.CLASS_INFO[cls]
    return (shape, rprior, h, T.zone(cls))


def run(rig, cls: str, prior_xy=None, prm=None):
    """Servo the object (believed at prior_xy, base_link) into OUR top-down zone. -> gurdy3 ServoResult."""
    saved = V.CLASS_INFO[cls]
    V.CLASS_INFO[cls] = _class_info(cls)                  # our zone for this run only (the copy itself is unchanged)
    try:
        return V.VisualServo(rig, prm or V.ServoParams(),
                             arm_reachable=lambda c, xy: T.plan(c, xy)["ok"]).run(cls, prior_xy=prior_xy)
    finally:
        V.CLASS_INFO[cls] = saved


def observe(cls: str, depth, K, T_base_opt, prior_xy=None, prm=None):
    """One gurdy3 observation (unchanged copy) with OUR zone for the class: the S5c look after the put-down."""
    saved = V.CLASS_INFO[cls]
    V.CLASS_INFO[cls] = _class_info(cls)
    try:
        return V.observe(depth, K, T_base_opt, cls, prm=prm or V.ServoParams(), prior_xy=prior_xy)
    finally:
        V.CLASS_INFO[cls] = saved
