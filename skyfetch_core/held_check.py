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


def check(depth, K, T_base_opt, cls: str, fingers=None) -> dict:
    d = np.asarray(depth, float)
    H, W = d.shape
    roi = d[H // 2 - ROI_HALF:H // 2 + ROI_HALF, W // 2 - ROI_HALF:W // 2 + ROI_HALF]
    valid = np.isfinite(roi) & (roi > 0)
    allv = np.isfinite(d) & (d > 0)
    floor = float(np.median(d[allv])) if allv.any() else None           # the floor fills the rest of the image
    blank = 1.0 - float(valid.mean())
    near = 0.0 if floor is None else float(((roi < floor - NEAR_MARGIN_M) & valid).mean())
    apart = T.fingers_apart(fingers, cls)
    held = bool(apart and blank >= BLANK_MIN and near <= NEAR_MAX_FRAC)
    why = f"fingers {'apart' if apart else 'closed'}, centre blank {blank:.2f}, nearer than floor {near:.3f}" + \
          (f", floor {floor:.3f} m" if floor is not None else "")
    return {"held": held, "blank": round(blank, 3), "near": round(near, 4), "floor_m": floor, "why": why}
