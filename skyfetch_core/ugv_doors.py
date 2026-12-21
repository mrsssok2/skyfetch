"""Hexapod door routes (flag ugv_door_crossing; user 2026-12-21, after the d2 near-miss). Like the drone's door
crossing (skyfetch_core/doors.py, whose door detection on the map is reused): a route through a door is rebuilt as
    start -(route)-> approach (door_approach_m before the door centre on its normal) -> centre -> exit (as far past)
    -(route)-> next door / goal.
Door clearances are NOT changed: legs use the same blocked mask (ugv.clearance_m) as before. The door centre comes
from the drone's map (no live scan on the hexapod): its error is the map's (S3: 0.02-0.08 m). Waypoints (x, y[, tag])."""
from __future__ import annotations

from skyfetch_core import doors as D
from skyfetch_core import grid as G


def _leg(g, blocked, a, b):
    from skyfetch_core.fetch_chain import _route
    if G.line_clear(g, blocked, a, b):
        return [a, b]
    pts = _route(g, blocked, a, b)
    return None if pts is None else [tuple(p[:2]) for p in pts]


def door_route(g: G.Grid, blocked, pts, u: dict):
    """-> (waypoints, doors) or (None, [{"centre", "why"}]) when a door on the route cannot be crossed aligned."""
    pts = [tuple(p[:2]) for p in pts]
    doors = D.find_doorways(g, pts, u["door_narrow_m"])
    if not doors:
        return pts, []
    L, Lmin = u["door_approach_m"], u["door_approach_min_m"]
    near_occ = G.blocked_mask(g, u["door_cross_clear_m"], False)
    out, info, cur = [pts[0]], [], pts[0]
    for d in doors:
        c, n = d.centre, d.normal
        if (cur[0] - c[0]) * n[0] + (cur[1] - c[1]) * n[1] > 0:
            n = (-n[0], -n[1])
        a = D._point(g, blocked, near_occ, c, n, -1.0, L, Lmin)
        b = D._point(g, blocked, near_occ, c, n, +1.0, L, Lmin)
        if a is None or b is None:
            return None, [{"centre": c, "why": "no approach / exit point on the door centreline"}]
        leg = _leg(g, blocked, cur, a)
        if leg is None:
            return None, [{"centre": c, "why": "no route to the approach point"}]
        out += leg[1:-1]
        out += [(a[0], a[1], "approach"), (c[0], c[1], "door"), (b[0], b[1], "exit")]
        info.append({"centre": c, "normal": n, "width": d.width})
        cur = b
    leg = _leg(g, blocked, cur, pts[-1])
    if leg is None:
        return None, [{"centre": None, "why": "no route from the last exit to the goal"}]
    out += leg[1:]
    return out, info


def measure(x: float, y: float, angles, ranges, guess, normal, u: dict):
    """Door from the hexapod's own 2D lidar scan at (x, y) (beam angles in the world frame) and the map's guess ->
    (Doorway, "") or (None, why): skyfetch_core.door_scan.measure_door with the ugv settings."""
    from skyfetch_core.door_scan import measure_door
    return measure_door(x, y, angles, ranges, guess, normal, u)
