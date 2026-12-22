"""Hexapod lidar stop guard (flag ugv_lidar_stop_guard; user 2026-12-22, after d5: the hexapod walked into an unmapped
wall). Independent of the map: from the robot's OWN 2D scan, stop if obstacle points lie ahead in the direction of
travel within footprint + margin, inside a corridor as wide as the footprint. Returns nearer than self_ignore_m are
the robot's own arm / carried object. Thresholds: config/safety.yaml ugv_lidar_guard."""
from __future__ import annotations

import math


def check(x: float, y: float, yaw: float, travel_world, angles_body, ranges, cfg: dict) -> dict:
    """travel_world = (dx, dy) direction of motion in the world (any length; zero = standing: never stops).
    -> {"stop", "n_ahead", "nearest_ahead_m"}."""
    tx, ty = travel_world
    n = math.hypot(tx, ty)
    if n < 1e-9:
        return {"stop": False, "n_ahead": 0, "nearest_ahead_m": None}
    tx, ty = tx / n, ty / n
    stop_d = cfg["footprint_r_m"] + cfg["stop_margin_m"]
    half = cfg["footprint_r_m"]
    ign = cfg["self_ignore_m"]
    k, nearest = 0, None
    for a, r in zip(angles_body, ranges):
        if r is None or not math.isfinite(r) or r < ign:
            continue
        aw = a + yaw
        px, py = r * math.cos(aw), r * math.sin(aw)          # relative to the robot, world axes
        along = px * tx + py * ty
        lat = -px * ty + py * tx
        if 0.0 < along <= stop_d and abs(lat) <= half:
            k += 1
            nearest = along if nearest is None else min(nearest, along)
    return {"stop": k >= cfg["min_points"], "n_ahead": k,
            "nearest_ahead_m": None if nearest is None else round(nearest, 3)}
