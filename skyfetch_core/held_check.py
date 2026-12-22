"""S5c drop check from the robot's OWN sensors, no ground truth (design.md §12.19, user 2026-12-21).

The wrist RGB-D camera looks along the gripper; a HELD object sits 2.5-4.5 cm in front of it, inside the 7 cm near
clip, and Gazebo returns no depth there (measured in the walk probe: centre blank 0.75-1.00 held, 0.00 empty). A
DROPPED object lying under the gripper shows up as valid depth NEARER than the floor (7-9 cm measured). So: held only
if the fingers are apart AND the image centre is mostly blank AND nothing in it is nearer than the floor.
Thresholds dev-tuned on the walk-probe frames (n = 1 per case, can + mini_extinguisher; small_box not measured).
"""
from __future__ import annotations

import numpy as np

from skyfetch_core import grasp_topdown as T

ROI_HALF = 30                 # px: centre 60 x 60 of the 320 x 240 wrist image
BLANK_MIN = 0.5               # held: >= this fraction of the centre without depth (held 0.75-1.00, dropped 0.00-0.65)
NEAR_MARGIN_M = 0.03          # valid depth this much nearer than the floor = something below the gripper
NEAR_MAX_FRAC = 0.01


# ---- class-specific rule (flag held_check_per_class; user 2026-12-21, decision 2) --------------------------------------
# Half-width of the object where the pads hold it (= each finger joint when closed on it), from the Gazebo collision
# geometry at grasp_topdown.grasp_h: measured held frames 0.0205 / 0.025 / 0.033 (within 0.1 mm).
HALF_WIDTH = {"can": 0.033, "mini_extinguisher": 0.025, "small_box": 0.025,
              "mini_cone": 0.0205,           # middle cylinder (r 0.0205) at grasp height 0.065
              "mini_toolbox": 0.010}         # handle bar 2 cm
FINGER_TOL_M = 0.003          # per finger: held frames within 0.0001; dropped / re-closed frames off by >= 0.0097
# Per-class wrist-view rule, dev-tuned on the walk-probe frames only:
#   "clear": centre mostly blank AND nothing nearer than the floor (can 0.99-1.00 / extinguisher 0.75-1.00 held);
#   "cone": only the centre blank fraction; the cone body below the gripper is always "near" (held 0.33-0.62,
#           dropped below 0.07-0.20, empty 0.00);
#   None: no dev frames yet (fingers only; reported as view rule untuned).
VIEW_RULE = {"can": "clear", "mini_extinguisher": "clear", "small_box": "clear", "mini_cone": "cone",
             "mini_toolbox": None}
CONE_BLANK_MIN = 0.30


def fingers_match(cls: str, fingers) -> bool:
    if fingers is None or len(fingers) == 0 or any(f is None or f != f for f in fingers):
        return False
    w = HALF_WIDTH[cls]
    return all(abs(float(f) - w) <= FINGER_TOL_M for f in fingers)


def decide(cls: str, fingers, blank: float, near: float) -> dict:
    fm = fingers_match(cls, fingers)
    rule = VIEW_RULE.get(cls)
    if rule == "clear":
        view = blank >= BLANK_MIN and near <= NEAR_MAX_FRAC
    elif rule == "cone":
        view = blank >= CONE_BLANK_MIN
    else:
        view = True
    fs = "?" if fingers is None else ",".join("?" if f is None else f"{float(f):.4f}" for f in fingers)
    why = f"fingers {fs} vs {HALF_WIDTH[cls]:.4f} +- {FINGER_TOL_M} {'ok' if fm else 'NO'}; view rule {rule or 'untuned'} " \
          f"{'ok' if view else 'NO'} (blank {blank:.2f}, near {near:.3f})"
    return {"held": bool(fm and view), "fingers_match": fm, "view_ok": bool(view), "view_rule": rule, "why": why}


# ---- fingers first (flag held_check_fingers_first; INC-2026-12-22-11, user 2026-12-22) -------------------------------
FLOOR_BAND = (0.008, 0.02)    # m above the fitted floor: an object lying on the floor (a held one is lifted >= 2.8 cm)
FLOOR_RADIUS_M = 0.2          # around the camera's floor projection
FLOOR_OBJ_MIN_PTS = 500       # dev rig frames: cone drops 2319-4152 points, held / empty 0-59


def floor_object_points(depth, K, T_base_opt) -> int:
    """Points of something lying on the floor near the gripper (FLOOR_BAND above the fitted floor plane)."""
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "third_party" / "gurdy_core"))
    from gurdy_core import low_obstacles as LO
    from gurdy_core import wrist_yaw as WY
    d = np.asarray(depth, float)
    H, W = d.shape
    fx, fy, cx, cy = K
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    ok = np.isfinite(d) & (d > 0)
    if ok.sum() < 50:
        return 0
    p = np.stack([(u[ok] - cx) / fx * d[ok], (v[ok] - cy) / fy * d[ok], d[ok]], -1)
    pts = LO.apply_T(np.asarray(T_base_opt), p)
    prm = WY.YawParams()
    n, dd, fit, _ = LO.fit_floor(pts[::4], LO.LowObstacleParams(stride=prm.stride, min_range=prm.near,
                                                                 max_range=prm.far, floor_band=0.08))
    if not fit:
        return 0
    Tf = WY._floor_T(n, dd)
    f = LO.apply_T(Tf, pts)
    cam = LO.apply_T(Tf, np.array([np.asarray(T_base_opt)[:3, 3]]))[0]
    r = np.hypot(f[:, 0] - cam[0], f[:, 1] - cam[1])
    lo, hi = FLOOR_BAND
    return int(((f[:, 2] >= lo) & (f[:, 2] <= hi) & (r <= FLOOR_RADIUS_M)).sum())


def decide_fingers_first(cls: str, fingers, floor_pts: int) -> dict:
    fm = fingers_match(cls, fingers)
    on_floor = floor_pts >= FLOOR_OBJ_MIN_PTS
    fs = "?" if fingers is None else ",".join("?" if f is None else f"{float(f):.4f}" for f in fingers)
    why = (f"fingers {fs} vs {HALF_WIDTH[cls]:.4f} +- {FINGER_TOL_M} {'ok' if fm else 'NO'}; "
           f"object on the floor near the gripper: {'YES' if on_floor else 'no'} ({floor_pts} points)")
    return {"held": bool(fm and not on_floor), "fingers_match": fm, "floor_object": on_floor, "floor_pts": floor_pts,
            "rule": "fingers_first", "why": why}


def check(depth, K, T_base_opt, cls: str, fingers=None, per_class: bool = False, fingers_first: bool = False) -> dict:
    d = np.asarray(depth, float)
    H, W = d.shape
    roi = d[H // 2 - ROI_HALF:H // 2 + ROI_HALF, W // 2 - ROI_HALF:W // 2 + ROI_HALF]
    valid = np.isfinite(roi) & (roi > 0)
    allv = np.isfinite(d) & (d > 0)
    floor = float(np.median(d[allv])) if allv.any() else None           # the floor fills the rest of the image
    blank = 1.0 - float(valid.mean())
    near = 0.0 if floor is None else float(((roi < floor - NEAR_MARGIN_M) & valid).mean())
    if fingers_first:                                    # flag held_check_fingers_first (user 2026-12-22)
        return decide_fingers_first(cls, fingers, floor_object_points(depth, K, T_base_opt))
    if per_class:                                        # flag held_check_per_class (user 2026-12-21)
        res = decide(cls, fingers, blank, near)
        res.update({"blank": round(blank, 3), "near": round(near, 4), "floor_m": floor})
        return res
    apart = T.fingers_apart(fingers, cls)
    held = bool(apart and blank >= BLANK_MIN and near <= NEAR_MAX_FRAC)
    why = f"fingers {'apart' if apart else 'closed'}, centre blank {blank:.2f}, nearer than floor {near:.3f}" + \
          (f", floor {floor:.3f} m" if floor is not None else "")
    return {"held": held, "blank": round(blank, 3), "near": round(near, 4), "floor_m": floor, "why": why}
