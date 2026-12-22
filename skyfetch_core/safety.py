"""Safety filter between every planner and PX4 (docs/design.md §6). Thresholds ONLY from config/safety.yaml.

Safety rules are always on (never behind a flag: a default-off safety rule would be a relaxed rule).
Every decision carries the rule id that caused it; callers log decisions on /uav/safety/status.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from skyfetch_core import world_spec as W
from skyfetch_core.config import safety as load_safety
from skyfetch_core.geometry import clamp, dist2, point_segment_dist

PASS, CLAMP, REJECT, LAND, RETURN, DESCEND, MOVE_AWAY, REFUSE, ALLOW = (
    "pass", "clamp", "reject", "land", "return", "descend", "move_away", "refuse", "allow")


@dataclass
class UavState:
    x: float
    y: float
    z: float                       # metres above the floor (ENU)
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    armed: bool = False
    landed: bool = True
    battery_pct: float = 100.0

    @property
    def xy(self):
        return (self.x, self.y)


@dataclass
class Decision:
    action: str
    rule: str = ""
    setpoint: tuple | None = None
    reason: str = ""
    extra: dict = field(default_factory=dict)


class SafetyFilter:
    def __init__(self, cfg: dict | None = None):
        c = cfg or load_safety()
        self.c = c
        g = c["geofence"]
        self.fence = (g["x_min"], g["x_max"], g["y_min"], g["y_max"])
        self.breach = g["breach_land_m"]
        self.alt_max = c["altitude"]["max_m"]
        self.alt_over = c["altitude"]["over_cap_descend_m"]
        self.person_m = c["people"]["min_horizontal_m"]
        self.pad_clear = c["people"]["pad_clear_m"]
        self.ugv_m = c["uav_ugv"]["min_horizontal_m"]
        self.planner_margin = c["keepout"]["planner_margin_m"]
        sp = c["speed"]
        self.vxy, self.vup, self.vdn = sp["max_xy_mps"], sp["max_up_mps"], sp["max_down_mps"]
        b = c["battery"]
        self.bat_takeoff, self.bat_return, self.bat_land = b["takeoff_min_pct"], b["return_pct"], b["emergency_land_pct"]
        self.p = c["payload"]

    # ---- setpoints -------------------------------------------------------------------------------------------
    def clamp_point(self, sp):
        x0, x1, y0, y1 = self.fence
        x, y, z = sp
        out = (clamp(x, x0, x1), clamp(y, y0, y1), clamp(z, 0.0, self.alt_max))
        rule = "geofence" if out[:2] != (x, y) else ("altitude" if out[2] != z else "")
        return out, rule

    def filter_setpoint(self, state: UavState, sp, people=(), ugv=None, margin: float = 0.0) -> Decision:
        """Goal or carrot from a planner -> PASS / CLAMP (fence, altitude) / REJECT (person, hexapod).
        margin (flag keepout_exact_check: keepout.planner_margin_m): the end point AND the straight segment from the
        current position are checked at min_horizontal_m + margin (exact distances, no grid)."""
        out, rule = self.clamp_point(sp)
        pm, um = self.person_m + margin, self.ugv_m + margin
        for p in people:
            if dist2(out, p) < pm or (not state.landed and point_segment_dist(p, state.xy, out) < pm):
                return Decision(REJECT, "people", None, "setpoint or path within the person distance")
        if ugv is not None and (dist2(out, ugv) < um
                                or (not state.landed and point_segment_dist(ugv, state.xy, out) < um)):
            return Decision(REJECT, "uav_ugv", None, "setpoint or path within the hexapod distance")
        return Decision(CLAMP if rule else PASS, rule, out)

    def limit_velocity(self, v) -> tuple[tuple[float, float, float], bool]:
        vx, vy, vz = v
        s = math.hypot(vx, vy)
        k = min(1.0, self.vxy / s) if s > 0 else 1.0
        out = (vx * k, vy * k, clamp(vz, -self.vdn, self.vup))
        return out, out != tuple(v)

    # ---- monitor (every tick, airborne) ----------------------------------------------------------------------
    def monitor(self, state: UavState, people=(), ugv=None, estop: bool = False) -> Decision | None:
        if state.landed:
            return None
        if estop:
            return Decision(LAND, "estop", reason="e-stop in the air: land, never cut motors")
        if state.battery_pct <= self.bat_land:
            return Decision(LAND, "battery", reason="battery at or below the emergency level")
        x0, x1, y0, y1 = self.fence
        out = max(x0 - state.x, state.x - x1, y0 - state.y, state.y - y1, 0.0)
        if out > self.breach:
            return Decision(LAND, "geofence", reason="outside the geofence")
        if state.z > self.alt_max + self.alt_over:
            return Decision(DESCEND, "altitude", (state.x, state.y, self.alt_max), "above the altitude cap")
        intruders = [(p, self.person_m, "people") for p in people if dist2(state.xy, p) < self.person_m]
        if ugv is not None and dist2(state.xy, ugv) < self.ugv_m:
            intruders.append((ugv, self.ugv_m, "uav_ugv"))
        if intruders:
            return Decision(MOVE_AWAY, intruders[0][2], self.away_point(state, [(p, r) for p, r, _ in intruders]),
                            "too close to a person / the hexapod")
        if state.battery_pct <= self.bat_return:
            return Decision(RETURN, "battery", reason="battery at or below the return level")
        return None

    def away_point(self, state: UavState, intruders) -> tuple[float, float, float]:
        """Point at the required distance + 0.3 m from the nearest intruder, directly away from it, inside the fence."""
        (p, r) = min(intruders, key=lambda t: dist2(state.xy, t[0]))
        dx, dy = state.x - p[0], state.y - p[1]
        d = math.hypot(dx, dy) or 1e-6
        if d < 1e-3:
            dx, dy, d = 1.0, 0.0, 1.0
        tx, ty = p[0] + dx / d * (r + 0.3), p[1] + dy / d * (r + 0.3)
        out, _ = self.clamp_point((tx, ty, state.z))
        return out

    # ---- discrete checks --------------------------------------------------------------------------------------
    def check_takeoff(self, state: UavState, people=(), ugv=None) -> Decision:
        if state.battery_pct < self.bat_takeoff:
            return Decision(REFUSE, "battery", reason="battery below the takeoff minimum")
        if any(dist2(state.xy, p) < self.pad_clear for p in people):
            return Decision(REFUSE, "people", reason="a person is too close to the takeoff spot")
        if ugv is not None and dist2(state.xy, ugv) < self.ugv_m:
            return Decision(REFUSE, "uav_ugv", reason="the hexapod is too close to the takeoff spot")
        return Decision(ALLOW)

    def landing_spot_clear(self, xy, people=(), ugv=None) -> bool:
        return all(dist2(xy, p) >= self.pad_clear for p in people) and (ugv is None or dist2(xy, ugv) >= self.ugv_m)

    def check_fetch(self, cls: str) -> Decision:
        if cls == W.PERSON:
            return Decision(REFUSE, "payload", reason="never pick up a person")
        if cls not in W.SMALL or W.SMALL[cls][1] > self.p["ugv_max_kg"]:
            return Decision(REFUSE, "payload", reason="object too big or too heavy for the hexapod arm")
        return Decision(ALLOW)

    @staticmethod
    def check_disarm(state: UavState) -> bool:
        return state.landed
