"""S4b report helpers (pure): FOUND correctness, first sight, false detections, chair clearance (user 2026-12-21)."""
from __future__ import annotations

import math

from skyfetch_core.depth_sim import CHAIR_PARTS

MATCH_M = 0.3          # a detection is "true" when it lands within this of a true object of its class (and colour)
GEAR_M = 0.25          # the x500's lowest point below base_link
HALF_SPAN_M = 0.38


def classify_detections(dets: list, objects: list, ask: dict) -> dict:
    """dets: node det_log rows {t, name, colour, est_xy}; objects: scenario objects (target + distractors)."""
    true_n, false_by = 0, {}
    false_ask, first = [], None
    for d in dets:
        est = d.get("est_xy")
        ok = est is not None and any(
            o["class"] == d["name"] and (o.get("color") is None or d.get("colour") in (None, o["color"]))
            and math.hypot(est[0] - o["x"], est[1] - o["y"]) <= MATCH_M for o in objects)
        if ok:
            true_n += 1
        else:
            false_by[d["name"]] = false_by.get(d["name"], 0) + 1
        is_ask = d["name"] == ask["class"] and (ask.get("color") is None or d.get("colour") == ask.get("color"))
        if is_ask and not ok:
            false_ask.append(d)
        if is_ask and ok and first is None:
            first = d
    return {"detections": len(dets), "true": true_n, "false": sum(false_by.values()), "false_by_class": false_by,
            "false_of_asked_class_and_colour": false_ask, "first_true_sight_of_target": first}


def found_correct(result: str, estimate_xy, target: dict | None) -> dict:
    if target is None:
        return {"correct": result in ("NOT_FOUND",), "why": "no target in the world"}
    err = None if estimate_xy is None else math.hypot(estimate_xy[0] - target["x"], estimate_xy[1] - target["y"])
    return {"correct": result == "FOUND" and err is not None and err <= MATCH_M, "error_m": None if err is None else round(err, 3)}


def chair_clearance(trace: list, chair_xy) -> dict:
    """trace rows [t, state, gx, gy, gz, ...] (ground truth). Per sample: the chair parts whose top is above the drone's
    lowest point (gz - GEAR_M) and their horizontal distance to the drone centre; a 'possible contact' is < HALF_SPAN_M."""
    best = (math.inf, None)
    for row in trace:
        t, gx, gy, gz = row[0], row[2], row[3], row[4]
        if gz < 0.3:
            continue
        low = gz - GEAR_M
        for (sx, sy, sz), (px, py, pz) in CHAIR_PARTS:
            if pz + sz / 2 <= low:
                continue
            dx = max(abs(gx - (chair_xy[0] + px)) - sx / 2, 0.0)
            dy = max(abs(gy - (chair_xy[1] + py)) - sy / 2, 0.0)
            d = math.hypot(dx, dy)
            if d < best[0]:
                best = (d, [round(t, 2), round(gx, 3), round(gy, 3), round(gz, 3)])
    return {"min_horizontal_m_to_parts_above_gear": None if best[1] is None else round(best[0], 3), "at": best[1],
            "possible_contact": best[0] < HALF_SPAN_M}
