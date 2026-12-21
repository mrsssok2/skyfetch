"""S5a minimal top-down grasp for the hexapod arm, no MoveIt (flag ugv_topdown_grasp; user-approved plan 2026-12-21).

Arm model, IK and collision capsules: gurdy3 gurdy_core/gurdy_core/arm.py (copied unchanged to third_party/gurdy_core,
docs/provenance.md). Placement helpers (base_pose_for, world_to_base), fingers_apart, TryResult and classify: copied from
gurdy3 gurdy_core/gurdy_core/grasp_test.py @ 10c0ea8. New here: the TOP-DOWN plan for every class (gurdy3 used side
grasps for round objects) and the zone = middle of the r interval behind the arm mount where the whole sequence
(pre-grasp 5 cm above -> straight descent -> grasp -> 5 cm lift) is within the joint limits and collision free.
The arm runs only at the 1 ms physics step (design.md §12.15).
"""
from __future__ import annotations

import math
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from skyfetch_core import world_spec as W

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "third_party" / "gurdy_core"))
from gurdy_core import arm as A  # noqa: E402

CFG = ROOT / "ros2_ws" / "src" / "gurdy_description" / "config"
LIFT = 0.05
PREGRASP = 0.05
N_STEPS = 5
HOLD_S = 5.0
FOOT_R = 0.34           # robot footprint circle (gurdy3 grasp_test)
MARGIN = 0.05
APPROACH = -math.pi / 2  # straight down
MODE_B_OFFSETS = [(0.02, 0.0), (0.0, 0.02), (-0.02, 0.0), (0.0, -0.02), (0.02 / math.sqrt(2), 0.02 / math.sqrt(2))]
_CACHE: dict = {}


def load():
    if "a" not in _CACHE:
        _CACHE["a"], _CACHE["robot"] = A.load_all(str(CFG / "robot.yaml"), str(CFG / "arm.yaml"))
    return _CACHE["a"], _CACHE["robot"]


# Grasp-centre heights that differ from the gurdy3 rule (S7 readiness, user 2026-12-21). small_box: the rule gives 3.0 cm,
# where the finger tips sit 4 mm above the floor, under the arm model's 5 mm collision margin (unchanged), so no top-down
# zone exists; at 3.5 cm the tips clear the floor by 9 mm and the pads still cover the box from 0.9 to 5 cm.
GRASP_H = {"small_box": 0.035,
           # mini_cone (2026-12-21): tips 6 mm above the 6 cm-wide lower step (top 0.039), pads on the middle cylinder
           "mini_cone": 0.065,
           # mini_toolbox (2026-12-21): gurdy3 PICKABLE grasp_h, pads on the handle bar (0.085-0.095), tips 1 cm above
           # the body top (0.06); the generic rule (top - 2 cm = 0.075) would put the tips into the body
           "mini_toolbox": 0.09}


def grasp_h(cls: str) -> float:
    """Grasp centre height above the floor for a top grasp (gurdy3 grasp_point 'top': 2 cm down the sides)."""
    if cls in GRASP_H:
        return GRASP_H[cls]
    o = A.PICKABLE[cls]
    h = o.get("height") or o["size"][2]
    return h - 0.02 if h > 0.04 else h / 2


def _feasible(cls: str, xy) -> bool:
    return plan(cls, xy)["ok"]


def zone(cls: str) -> tuple:
    """Body-frame (x, y) of the object: the middle of the feasible distance interval straight behind the mount."""
    if ("zone", cls) not in _CACHE:
        a, _ = load()
        ok = [r for r in np.arange(0.0, 0.40, 0.005) if _feasible(cls, (a.M[0] - r, 0.0))]
        if not ok:
            raise ValueError(f"no top-down grasp zone for {cls}")
        r = (ok[0] + ok[-1]) / 2
        _CACHE[("zone", cls)] = (round(float(a.M[0] - r), 4), 0.0)
    return _CACHE[("zone", cls)]


def plan(cls: str, xy_body, roll: float = 0.0) -> dict:
    """Top-down waypoints for the object at body-frame xy (on the floor). waypoints[0] = pre-grasp, descent, grasp at
    i_grasp, then the lift. Every waypoint within the joint limits and collision free (gurdy3 capsule model)."""
    a, robot = load()
    gz = A.ground_z(robot)
    o = A.PICKABLE[cls]
    opening = min(0.08, o["grip_w"] + 0.015)
    g = np.array([xy_body[0], xy_body[1], gz + grasp_h(cls)])
    targets = [g + [0, 0, PREGRASP * (1 - k / N_STEPS)] for k in range(N_STEPS)] + [g] + \
        [g + [0, 0, LIFT * k / N_STEPS] for k in range(1, N_STEPS + 1)]
    qs = []
    for t in targets:
        q = A.ik(a, t, APPROACH, roll, elbow_up=True)
        if q is None or not A.within_limits(a, q) or not A.collision_free(a, q, robot, gz, opening=opening):
            return {"ok": False, "reason": f"waypoint z {t[2] - gz:.3f} m out of reach / limits / collision"}
        qs.append([float(v) for v in q])
    return {"ok": True, "reason": "", "waypoints": qs, "targets": [[float(v) for v in t] for t in targets],
            "i_grasp": N_STEPS, "opening": opening, "roll": float(roll)}


# ------------------------------------------------------------------ placement (gurdy3 grasp_test, adapted to world_spec)
def base_pose_for(obj_xy, zone_xy, yaw):
    """Robot base pose (x, y, yaw) that puts the object at base-frame `zone_xy`."""
    c, s = math.cos(yaw), math.sin(yaw)
    zx, zy = zone_xy
    return obj_xy[0] - (c * zx - s * zy), obj_xy[1] - (s * zx + c * zy), yaw


def world_to_base(pose, p):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = p[0] - x, p[1] - y
    return c * dx + s * dy, -s * dx + c * dy


def place(obj: dict, estimate_offset=(0.0, 0.0), n_yaw: int = 24) -> dict | None:
    """Robot pose putting the (ESTIMATED = true + offset) object at the zone; the yaw with the most wall clearance."""
    est = (obj["x"] + estimate_offset[0], obj["y"] + estimate_offset[1])
    z = zone(obj["class"])
    best = None
    for k in range(n_yaw):
        yaw = -math.pi + 2 * math.pi * k / n_yaw
        x, y, _ = base_pose_for(est, z, yaw)
        cl = W.dist_to_walls(x, y) - FOOT_R
        if cl >= MARGIN and (best is None or cl > best["clearance"]):
            best = {"x": round(x, 6), "y": round(y, 6), "yaw": round(yaw, 6), "clearance": round(cl, 3),
                    "estimate": [round(v, 4) for v in est]}
    if best is not None:                                  # exact (unrounded) pose for the chosen yaw
        best["x"], best["y"], _ = base_pose_for(est, z, best["yaw"])
    return best


# ------------------------------------------------------------------ outcome (gurdy3 grasp_test, copied)
def fingers_apart(fingers, cls: str, frac: float = 0.5) -> bool:
    if fingers is None or any(f is None or f != f for f in fingers):
        return True
    return float(sum(fingers)) >= frac * float(A.PICKABLE[cls]["grip_w"])


@dataclass
class TryResult:
    outcome: str                 # success | slipped | dropped | missed | error
    lifted: float = 0.0
    sank: float = 0.0
    end_rise: float = 0.0
    knocked: bool = False
    detail: str = ""

    def to_dict(self):
        r = lambda v: round(float(v), 4)    # noqa: E731
        return {"outcome": self.outcome, "lifted": r(self.lifted), "sank": r(self.sank), "end_rise": r(self.end_rise),
                "knocked": self.knocked, "detail": self.detail}


def classify(z_rest: float, lift_z: list, hold_z: list, xy_rest=None, xy_at_close=None, lift: float = LIFT,
             slip_tol: float = 0.01, drop_tol: float = 0.01, lifted_frac: float = 0.6, knock_tol: float = 0.03,
             fingers_hold=None, cls: str | None = None) -> TryResult:
    knocked = bool(xy_rest is not None and xy_at_close is not None
                   and math.hypot(xy_at_close[0] - xy_rest[0], xy_at_close[1] - xy_rest[1]) > knock_tol)
    if not lift_z and not hold_z:
        return TryResult("error", detail="no object pose samples", knocked=knocked)
    rise = [z - z_rest for z in list(lift_z) + list(hold_z)]
    top = max(rise)
    if top < lifted_frac * lift:
        return TryResult("missed", top, 0.0, rise[-1], knocked, f"rose only {top * 100:.1f} cm")
    if cls is not None and not fingers_apart(fingers_hold, cls):
        return TryResult("missed", top, 0.0, rise[-1], knocked,
                         f"fingers closed ({sum(fingers_hold) * 1000:.0f} mm): not held between them (wedged)")
    h = [z - z_rest for z in hold_z] or [rise[-1]]
    start, low, end = h[0], min(h), h[-1]
    sank = max(start - low, 0.0)
    if low <= drop_tol or end <= drop_tol:
        return TryResult("dropped", top, sank, end, knocked, "back on the floor during the hold")
    if sank > slip_tol or end < lifted_frac * lift:
        return TryResult("slipped", top, sank, end, knocked, f"sank {sank * 100:.1f} cm in the fingers")
    return TryResult("success", top, sank, end, knocked)
