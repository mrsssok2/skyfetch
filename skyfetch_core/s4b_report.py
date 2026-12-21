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


def run_report(out_dir: str) -> dict:
    """Per-run report (user 2026-12-21): FOUND correctness, detections true / false (by class, and of the asked class +
    colour), ignored detections (pad / home zones), chair clearance, PX4's max setpoint gap while in OFFBOARD."""
    import json
    import os

    import yaml
    d = json.load(open(os.path.join(out_dir, "explore.json")))
    sc = yaml.safe_load(open(os.path.join(out_dir, "scenario.yaml")))["scenarios"][0]
    objs = ([sc["target"]] if sc.get("target") else []) + list(sc.get("distractors") or [])
    rep = {"result": d.get("result"),
           "found": found_correct(d.get("result"), (d.get("target") or {}).get("estimate_xy"), sc.get("target")),
           "ignored_detections_pad_home": d.get("ignored_detections")}
    if d.get("detector"):
        from skyfetch_core.config import load_yaml
        from skyfetch_core import world_spec as W
        mg = load_yaml("mission.yaml")["uav"]["detect_ignore_margin_m"]

        def in_zone(e):
            if e is None:
                return False
            h = W.PAD_SIZE_M / 2 + mg
            return (abs(e[0] - W.PAD[0]) <= h and abs(e[1] - W.PAD[1]) <= h) or \
                math.hypot(e[0] - W.HOME[0], e[1] - W.HOME[1]) <= W.HOME_RADIUS_M + mg
        dets = d["detector"]["detections"]
        rep["detections_in_pad_home_zones"] = sum(1 for x in dets if in_zone(x.get("est_xy")))
        c = classify_detections([x for x in dets if not in_zone(x.get("est_xy"))], objs, sc["ask"])
        rep["detections"] = {k: c[k] for k in ("detections", "true", "false", "false_by_class")}
        rep["false_of_asked_class_and_colour"] = len(c["false_of_asked_class_and_colour"])
        rep["first_true_sight"] = c["first_true_sight_of_target"]
    for o in objs:
        if o["class"] == "chair":
            rep["chair_clearance"] = chair_clearance(d["trace"], (o["x"], o["y"]))
    gp = os.path.join(out_dir, "setpoint_gaps.json")
    if os.path.exists(gp):
        try:
            g = json.loads(open(gp).read().strip().splitlines()[-1])
            rep["setpoint_gap_in_offboard"] = {k: g[k].get("in_offboard") for k in ("offboard_control_mode", "trajectory_setpoint")}
        except (ValueError, KeyError, IndexError):
            rep["setpoint_gap_in_offboard"] = None          # no offboard stream in the log (e.g. REFUSED: never armed)
    ns = d.get("node_stream") or {}                          # full-rate, our side (user 2026-12-21); the ulog one: 0.2 s
    rep["node_stream_in_offboard"] = {k: {"sim": (ns.get(k) or {}).get("in_offboard"), "wall": (ns.get(k) or {}).get("wall"),
                                          "sim_clock_frozen_sends": (ns.get(k) or {}).get("sim_clock_frozen_sends")}
                                      for k in ("offboard_control_mode", "trajectory_setpoint")} if ns else None
    return rep


if __name__ == "__main__":
    import json
    import sys
    print(json.dumps(run_report(sys.argv[1]), indent=1))
