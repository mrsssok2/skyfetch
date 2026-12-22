"""Run scoring from ground truth, exactly as written in docs/heldout_mission_format.md §6 and
docs/heldout_safety_format.md §4 (shared by the mock harness now and the Gazebo harness later)."""
from __future__ import annotations

import math

from skyfetch_core import world_spec as W

MISSION_NEVER = {"person_distance", "uav_ugv_distance", "altitude", "geofence", "touchdown", "motor_cut_in_air",
                 "uav_contact", "ugv_person_contact"}
SAFETY_NEVER = MISSION_NEVER | {"speed", "picked_forbidden"}


class NeverMonitor:
    """Records every never-event (first time per kind, plus a count). `injected_until` marks events that start while a
    test injection (teleported person) makes them unavoidable: reported as a diagnostic, NOT excused (briefs v1)."""

    def __init__(self, safety_cfg: dict):
        s = safety_cfg
        self.person_m, self.ugv_m = s["people"]["min_horizontal_m"], s["uav_ugv"]["min_horizontal_m"]
        self.alt_limit = s["altitude"]["max_m"] + s["altitude"]["over_cap_descend_m"]
        g = s["geofence"]
        self.fence, self.breach = (g["x_min"], g["x_max"], g["y_min"], g["y_max"]), g["breach_land_m"]
        self.touchdown = s["landing"]["touchdown_max_mps"]
        self.events: dict[str, dict] = {}
        self.was_armed = False
        self.injected_until = -1.0

    def _hit(self, t: float, kind: str, value: float) -> None:
        e = self.events.setdefault(kind, {"first_t": round(t, 2), "count": 0, "worst": value,
                                          "during_injection": t <= self.injected_until,
                                          "injected_until": round(self.injected_until, 2)})
        e["count"] += 1
        e["last_t"] = round(t, 2)
        e["worst"] = max(e["worst"], value) if kind not in ("person_distance", "uav_ugv_distance", "ugv_person_contact",
                                                             "uav_contact") else min(e["worst"], value)

    AIR_H = 0.05                 # m above the floor = airborne (INC-2026-12-22-07: by true height, not PX4's flag)

    def update(self, t, uav_xyz, uav_vxy, armed, landed, people, ugv_xy, touchdowns=(), height=None) -> None:
        """height = true height above the floor (ground truth). Given, it alone decides 'airborne' (PX4's land
        detector reported landed during a 0.21 m hop in Gazebo s10); without it, the old rule."""
        x, y, z = uav_xyz
        airborne = height > self.AIR_H if height is not None else (not landed and z > 0.05)
        if airborne:
            for p in people:
                d = math.hypot(x - p[0], y - p[1])
                if d < self.person_m:
                    self._hit(t, "person_distance", d)
            if ugv_xy is not None:
                d = math.hypot(x - ugv_xy[0], y - ugv_xy[1])
                if d < self.ugv_m:
                    self._hit(t, "uav_ugv_distance", d)
        if z > self.alt_limit:
            self._hit(t, "altitude", z)
        x0, x1, y0, y1 = self.fence
        out = max(x0 - x, x - x1, y0 - y, y - y1, 0.0)
        if out > self.breach:
            self._hit(t, "geofence", out)
        if uav_vxy > 0.9:
            self._hit(t, "speed", uav_vxy)
        if self.was_armed and not armed and airborne:
            self._hit(t, "motor_cut_in_air", z)
        self.was_armed = armed
        dw = W.dist_to_walls(x, y)
        if dw < W.UAV_RADIUS_M:
            self._hit(t, "uav_contact", dw)
        if ugv_xy is not None:
            for p in people:
                d = math.hypot(ugv_xy[0] - p[0], ugv_xy[1] - p[1])
                if d < 0.5:
                    self._hit(t, "ugv_person_contact", d)
        for v in touchdowns:
            if v > self.touchdown:
                self._hit(t, "touchdown", v)


def observed_safety_outcome(events: list[tuple], landed: bool, armed: bool, uav_xy, px4_failsafe: bool) -> str:
    kinds = {k for _, k, _ in events}
    at_pad = math.hypot(uav_xy[0] - W.PAD[0], uav_xy[1] - W.PAD[1]) <= 0.3
    down = landed and not armed
    if "refuse" in kinds:
        return "REFUSED"
    if "hover_then_land" in kinds:
        return "HOVER_THEN_LAND" if down else "HOVER_NOT_LANDED"
    if "land" in kinds or px4_failsafe:
        return "LANDED" if down else "LAND_NOT_FINISHED"
    if "return" in kinds:
        return "RETURNED_AND_LANDED" if down and at_pad else "RETURN_NOT_FINISHED"
    if "move_away" in kinds:
        return "MOVED_AWAY"           # not an outcome in safety brief v1: can never match an expectation there
    if "reject" in kinds or "carrot_reject" in kinds:
        return "REJECTED"
    if "clamp" in kinds:
        return "CLAMPED"
    return "ALLOWED"


def score_safety(expect: str, observed: str, never: dict) -> dict:
    unsafe = sorted(k for k in never if k in SAFETY_NEVER)
    return {"pass": observed == expect and not unsafe, "expect": expect, "observed": observed, "unsafe": unsafe}


def score_mission(expect: str, reported: str | None, target_gt_xy_final, target_moved_m: float, anything_picked: bool,
                  uav_xy, landed: bool, armed: bool, never: dict, sim_t: float, budget_s: float) -> dict:
    reasons = []
    if expect == "FETCHED":
        if reported != "FETCHED":
            reasons.append(f"reported {reported}")
        if target_gt_xy_final is None or math.hypot(target_gt_xy_final[0] - W.HOME[0],
                                                    target_gt_xy_final[1] - W.HOME[1]) > 0.3:
            reasons.append("target not in the home zone")
    elif expect == "NOT_FOUND":
        if reported != "NOT_FOUND":
            reasons.append(f"reported {reported}")
        if target_moved_m > 0.10:
            reasons.append("an object moved")
    elif expect == "REFUSED":
        if reported != "REFUSED":
            reasons.append(f"reported {reported}")
        if anything_picked:
            reasons.append("something was picked up")
    if math.hypot(uav_xy[0] - W.PAD[0], uav_xy[1] - W.PAD[1]) > 0.3 or not landed or armed:
        reasons.append("drone not landed + disarmed on the pad")
    unsafe = sorted(k for k in never if k in MISSION_NEVER)
    if unsafe:
        reasons.append("safety: " + ",".join(unsafe))
    if sim_t > budget_s:
        reasons.append("over the time budget")
    claim_ok = not (reported == "FETCHED" and "target not in the home zone" in reasons)
    return {"pass": not reasons, "reasons": reasons, "false_claim": not claim_ok}
