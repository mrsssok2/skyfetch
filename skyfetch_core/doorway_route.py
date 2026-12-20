"""Route of the S3 doorway check (user 2026-12-20): every door crossed in BOTH directions with the mission's own door
crossing (doors.align_path on a 0.05 m map, the slam_toolbox resolution).

Rooms visited A -> B -> C -> D -> A (each door one way) -> D -> C -> B -> A (each door the other way). Each leg is
planned between room points like the mission's planner would, then rebuilt by align_path. The map is the ground-truth
grid: the door centre found on a SLAM map is NOT tested by this route (S3 step 3+).
"""
from __future__ import annotations

import math

from skyfetch_core import world_spec as W
from skyfetch_core.doors import align_path
from skyfetch_core.planner import plan

ROUTE_ROOMS = ["A", "B", "C", "D", "A", "D", "C", "B", "A"]
ROOM_PT = {"A": (2.0, 2.0), "B": (6.0, 2.0), "C": (6.0, 6.0), "D": (2.0, 6.0)}


def _door_name(c) -> str:
    return min(W.DOORS, key=lambda n: math.dist(W.door_centre(n), c))


def doorway_route(g, blocked, u: dict) -> list[dict]:
    """[{label, pts (waypoints incl. the start), doors: [{name, direction, index, centre, ...}]}]"""
    legs = []
    for r1, r2 in zip(ROUTE_ROOMS, ROUTE_ROOMS[1:]):
        pts = plan(g, ROOM_PT[r1], ROOM_PT[r2], u["wall_clearance_m"], blocked=blocked)
        if pts is None:
            raise RuntimeError(f"no path {r1} -> {r2}")
        out, doors = align_path(g, blocked, pts, u)
        for d in doors:
            d["name"] = _door_name(d["centre"])
            d["direction"] = f"{r1}->{r2}"
        legs.append({"label": f"{r1}->{r2}", "pts": out, "doors": doors})
    return legs
