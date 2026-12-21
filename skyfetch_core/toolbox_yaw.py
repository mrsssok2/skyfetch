"""Handle axis from the wrist camera + the wrist roll across it (flag ugv_wrist_yaw; user 2026-12-21, decision 2).

The yaw estimate is gurdy3's wrist_yaw.estimate_yaw (unchanged copy, third_party/gurdy_core, provenance): RANSAC floor,
then the principal axis of the points above 8 cm (the handle bar). The roll follows gurdy3 grasp_test.best_roll
(copied, provenance): the finger closing axis (palm y in base_link) is turned along the object's SHORT side; our copy
scans the roll range on a finer grid (0.25 deg instead of 64 samples) and is evaluated at OUR top-down grasp pose.
Below MIN_CONF (gurdy3 fetch_robot yaw_min_conf 0.5) the grasp is REFUSED, never guessed: a toolbox gripped along its
handle would not close on anything."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

from skyfetch_core import grasp_topdown as T

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "third_party" / "gurdy_core"))
from gurdy_core import wrist_yaw as WY  # noqa: E402

MIN_CONF = 0.5
circ_err = WY.circ_err


def finger_axis_xy(a, q):
    """gurdy3 grasp_test._finger_axis_xy (copy): the finger closing axis (palm y) in base_link xy, unit, or None."""
    R = T.A.T_base_palm(a, q)[:3, :3]
    v = R[:2, 1]
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-6 else None


def best_roll(cls: str, xy_body, obj_yaw_base: float | None, step_deg: float = 0.25) -> float:
    """gurdy3 grasp_test.best_roll (adapted): wrist roll at our grasp pose so the closing axis lies along the object's
    short side. None yaw / not a top-grasp class: 0."""
    o = T.A.PICKABLE[cls]
    if obj_yaw_base is None or o["grasp"] != "top":
        return 0.0
    p = T.plan(cls, xy_body)
    if not p["ok"]:
        return 0.0
    a, _ = T.load()
    sx, sy = o["size"][:2]
    short = obj_yaw_base + (0.0 if sx <= sy else math.pi / 2)
    u = np.array([math.cos(short), math.sin(short)])
    lo, hi = a.limits["arm_wrist_roll"]
    q = np.array(p["waypoints"][p["i_grasp"]], float)
    best, bv = 0.0, -1.0
    for r in np.arange(lo, hi + 1e-9, math.radians(step_deg)):
        q[4] = r
        f = finger_axis_xy(a, q)
        if f is None:
            continue
        v = abs(float(f @ u))
        if v > bv + 1e-12:
            best, bv = float(r), v
    return best


def decide(depth, K, T_base_opt, cls: str, xy_hint=None) -> dict:
    """-> {"ok", "roll" (None when refused), "yaw_est" (gurdy3 YawEstimate dict), "why"}."""
    if cls in WY.SYMMETRIC:
        return {"ok": True, "roll": 0.0, "yaw_est": {"method": "symmetric"}, "why": ""}
    if depth is None:
        return {"ok": False, "roll": None, "yaw_est": None, "why": "no wrist frame"}
    est = WY.estimate_yaw(np.asarray(depth), K, np.asarray(T_base_opt), cls, xy_hint=xy_hint)
    d = est.to_dict()
    if est.yaw is None or est.confidence < MIN_CONF:
        return {"ok": False, "roll": None, "yaw_est": d,
                "why": f"yaw not known well enough ({est.method}, confidence {est.confidence:.2f} < {MIN_CONF}: {est.reason})"}
    return {"ok": True, "roll": best_roll(cls, xy_hint, est.yaw), "yaw_est": d, "why": ""}


# ---- re-view before refusing (user 2026-12-21, decision 1) ----------------------------------------------------------
# The servo view sits about as high as the arm can look at the zone (camera <= 0.267 m above the floor), so a fixed
# higher pose does not help; the partial views come from objects the servo leaves up to tol_arm (4 cm) off the zone.
# The re-view AIMS the wrist camera at the object the servo measured: the highest pose of config/review_poses.json
# (scripts/review_pose_table.py) whose optical axis meets the handle-top plane within AIM_TOL of it. Host check
# (wrist_sim, 12 yaws x zone / 2 / 4 cm in 8 directions, +-3 mm measurement noise): 204/204 uncut, <= 0.26 deg at
# AIM_TOL 0.02; at 0.005 / 0.01 the 4 cm-forward cases have no reachable pose.
AIM_TOL = 0.02
_TABLE: dict = {}


def review_q(cls: str, xy) -> list | None:
    import json
    from skyfetch_core import REPO_ROOT
    if cls not in _TABLE:
        _TABLE[cls] = json.loads((REPO_ROOT / "config" / "review_poses.json").read_text())[cls]["poses"]
    c = [r for r in _TABLE[cls] if math.dist(r["aim"], xy) <= AIM_TOL]
    return list(max(c, key=lambda r: r["cam_h"])["q"]) if c else None


def _usable(dec: dict) -> bool:
    e = dec.get("yaw_est") or {}
    return bool(dec.get("ok")) and not e.get("partial")


def decide_with_review(look, review, cls: str, xy_hint) -> dict:
    """look() -> (depth, K, T) at the current (servo) view; review() moves the arm to review_q(cls, xy) and returns a
    frame (None: no pose aims there).
    -> decide() result + "views" (1 or 2) + "first" (the first look). A partial view never passes."""
    if cls in WY.SYMMETRIC:
        return {"ok": True, "roll": 0.0, "yaw_est": {"method": "symmetric"}, "why": "", "views": 0}
    first = decide(*look(), cls, xy_hint=xy_hint)
    if _usable(first):
        return dict(first, views=1)
    fr = review()
    if fr is None:
        return dict(first, ok=False, roll=None, why="partial view and no re-view pose aims at the object", views=1)
    second = decide(*fr, cls, xy_hint=xy_hint)
    if _usable(second):
        return dict(second, views=2, first=first)
    e = second.get("yaw_est") or {}
    why = "handle still partial (cut by the image border) after the re-view" if e.get("partial") and second.get("ok") \
        else (second.get("why") or "no usable handle view")
    return dict(second, ok=False, roll=None, why=why, views=2, first=first)
