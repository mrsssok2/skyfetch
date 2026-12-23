"""S5c chain report (design.md §12.18): one run dir of scripts/s5c_chain.sh -> scored from Gazebo ground truth (brief §6),
plus per-phase timing, RAM per phase, slip, uav_ugv minimum, offboard setpoint gap and false detections.

usage: python -m skyfetch_core.s5c_report results/s5c/<id>_<ts>
"""
from __future__ import annotations

import json
import math
import os
import re

import yaml

from skyfetch_core import world_spec as W
from skyfetch_core.config import load_yaml
from skyfetch_core.scoring import score_mission

ON_FLOOR_DZ_M = 0.02          # the object's centre within 2 cm of its rest height = on the floor (not held, not on top of something)
UPRIGHT_TILT_RAD = 0.3


FOOT_R = 0.34              # hexapod footprint circle (skyfetch_core.grasp_topdown.FOOT_R)
CROSS_NEAR_M = 0.8         # a sample this close to a door centre belongs to that door's crossing
WALL_BAND_M = 0.25         # ... and within this of the wall line it is inside the door (off-centre measured there)


def door_crossings(samples) -> list[dict]:
    """Per door crossing (consecutive (x, y) samples near one door): min footprint-to-wall gap (ground truth,
    W.dist_to_walls - FOOT_R) and the max offset from the door centre inside the wall band. Report only."""
    out, cur = [], None
    for x, y, *_ in samples:
        near = None
        for name in W.DOORS:
            cx, cy = W.door_centre(name)
            if math.hypot(x - cx, y - cy) <= CROSS_NEAR_M:
                near = name
        if near is None or (cur is not None and cur["door"] != near):
            if cur is not None:
                out.append(cur)
            cur = None
        if near is None:
            continue
        if cur is None:
            cur = {"door": near, "n": 0, "min_gap_m": None, "max_off_centre_m": 0.0, "_in": False}
        axis = W.DOORS[near][0]
        cx, cy = W.door_centre(near)
        g = W.dist_to_walls(x, y) - FOOT_R
        cur["n"] += 1
        cur["min_gap_m"] = round(g, 4) if cur["min_gap_m"] is None else min(cur["min_gap_m"], round(g, 4))
        across, along = (x - cx, y - cy) if axis == "x" else (y - cy, x - cx)
        if abs(across) <= WALL_BAND_M:
            cur["_in"] = True
            cur["max_off_centre_m"] = max(cur["max_off_centre_m"], round(abs(along), 4))
    if cur is not None:
        out.append(cur)
    res = []
    for c in out:
        c["crossed"] = c.pop("_in")
        res.append(c)
    return res


def scan_vs_truth(door_recs) -> list[dict]:
    """Per hexapod door stop (Follower.doors / Chain door records): the live-scan door centre and the map's centre vs
    the TRUE door centre (world_spec), lateral = along the wall. Ground truth, report only."""
    out = []
    for r in door_recs or []:
        mc = r.get("map_centre")
        ref = r.get("measured_centre") or mc
        if ref is None:
            continue
        name = min(W.DOORS, key=lambda n: math.dist(W.door_centre(n), ref))
        axis = W.DOORS[name][0]
        cx, cy = W.door_centre(name)

        def lat(p):
            return None if p is None else round(abs(p[1] - cy) if axis == "x" else abs(p[0] - cx), 4)
        out.append({"door": name, "source": r.get("source"), "aligned": r.get("aligned"),
                    "scan_lateral_err_m": lat(r.get("measured_centre")), "map_lateral_err_m": lat(mc),
                    "offset_at_check_m": r.get("offset_m"), "measure_fails": r.get("measure_fails"),
                    "measure_why": r.get("measure_why")})
    return out


def _summary(path):
    out = {}
    if os.path.exists(path):
        for line in open(path):
            m = re.match(r"(\w+)=(\S+)", line.strip())
            if m and m.group(1) in ("wsl_used_peak_mb", "container_peak_mib", "wall_s", "rc"):
                out[m.group(1)] = m.group(2)
    return out


def _blocks(path):
    """object_poses*.txt -> [(name, block text)], one per '== name' header (INC-2026-12-23-11)."""
    if not os.path.exists(path):
        return []
    parts = re.split(r"^== (\S+)\s*$", open(path).read(), flags=re.M)
    return list(zip(parts[1::2], parts[2::2]))


def _poses(path):
    """object_poses*.txt -> {name: (x, y, z)}; a header without a pose is left out (never the next one's pose)."""
    out = {}
    for n, b in _blocks(path):
        m = re.search(r"\[\s*([-\d.e]+)\s+([-\d.e]+)\s+([-\d.e]+)\s*\]", b)
        if m:
            out[n] = tuple(float(v) for v in m.groups())
    return out


def _missing_poses(path) -> list:
    return [n for n, b in _blocks(path) if not re.search(r"\[\s*[-\d.e]+\s+[-\d.e]+\s+[-\d.e]+\s*\]", b)]


def drone_phases(d: dict) -> list:
    """Drone phase timing (sim s) from the node's state log + events: takeoff -> target found -> landed."""
    sl = d.get("state_log") or []
    if not sl:
        return []
    t0 = sl[0][0]
    found = next((t for t, k, *_ in d.get("events") or [] if k == "target_confirmed"), None)
    ret = next((t for t, s in sl if s == "RETURN"), None)
    land = d.get("px4_landed_at")
    end = sl[-1][0]
    marks = [("takeoff_to_target_confirmed", t0, found), ("target_confirmed_to_return", found, ret),
             ("return_and_land", ret, land), ("whole_drone_mission", t0, end)]
    return [{"phase": n, "sim_s": round(b - a, 1)} for n, a, b in marks if a is not None and b is not None]


def report(run: str) -> dict:
    sc = yaml.safe_load(open(os.path.join(run, "scenario.yaml")))["scenarios"][0]
    dd, hd = os.path.join(run, "drone"), os.path.join(run, "hexapod")
    if not os.path.exists(os.path.join(dd, "explore.json")):
        return {"id": sc["id"], "expect": sc["expect"], "reported": None, "pass": False,
                "reasons": ["no drone-phase result (see drone/run.log)"], "false_claim": False}
    d = json.load(open(os.path.join(dd, "explore.json")))
    h = json.load(open(os.path.join(hd, "hexapod.json"))) if os.path.exists(os.path.join(hd, "hexapod.json")) else None
    rr = os.path.join(dd, "run_report.json")
    try:
        rr = json.load(open(rr))
    except (OSError, ValueError):
        rr = {}
    chain = (h or {}).get("chain") or {}
    reported = ("FETCHED" if chain.get("result") == "DELIVERED" else chain.get("result")) if h else d.get("result")
    start = _poses(os.path.join(dd, "object_poses.txt"))
    end = dict(_poses(os.path.join(dd, "object_poses_end.txt")))
    if h:
        end.update({n: tuple(p[:3]) for n, p in (h.get("objects_end") or {}).items() if p})
    t = sc.get("target")
    tname = f"obj_{t['class']}_{t['color'] or 'none'}" if t else None
    tgt_final = end.get(tname)[:2] if tname and end.get(tname) else None
    moved = max([math.hypot(end[n][0] - start[n][0], end[n][1] - start[n][1]) for n in start if n in end] or [0.0])
    missing_end = [n for n in start if n not in end]          # INC-2026-12-23-11: unknown is not "moved"
    picked = any(e[1] == "grasped" for e in chain.get("events") or [])
    pe, fg = d.get("px4_end") or {}, d.get("final_gt") or [math.nan, math.nan]
    sim_total = (d.get("sim_s") or 0.0) + ((h or {}).get("hexapod_sim_s") or 0.0)
    budget = load_yaml("mission.yaml")["mission"]["time_budget_s"]
    sc_res = score_mission(sc["expect"], reported, tgt_final, moved, picked, (fg[0], fg[1]), bool(pe.get("landed")),
                           bool(pe.get("armed", True)), d.get("never") or {}, sim_total, budget)
    if missing_end:
        sc_res["reasons"].append("end pose missing: " + ",".join(missing_end))
        sc_res["pass"] = False
    tf = (h or {}).get("target_final")
    if sc["expect"] == "FETCHED" and tf and (abs(tf["dz_vs_rest"]) > ON_FLOOR_DZ_M or tf["tilt_rad"] > UPRIGHT_TILT_RAD):
        sc_res["reasons"].append(f"target not resting on the floor (dz {tf['dz_vs_rest']}, tilt {tf['tilt_rad']})")
        sc_res["pass"] = False
    return {
        "id": sc["id"], "expect": sc["expect"], "reported": reported, **sc_res,
        "drone": {"result": d.get("result"), "target": d.get("target"), "landing_err_m": d.get("landing_err_m"),
                  "touchdown_mps": d.get("touchdown_mps"), "never": d.get("never"), "safety_stop": d.get("safety_stop"),
                  "uav_ugv": d.get("uav_ugv"), "px4_end": pe, "rtf": d.get("rtf"), "phases": drone_phases(d),
                  "sim_s": d.get("sim_s"), "contacts": d.get("contact_msgs_total"),
                  "setpoint_gap_in_offboard": rr.get("setpoint_gap_in_offboard"),
                  "node_stream_in_offboard": rr.get("node_stream_in_offboard"), "detections": rr.get("detections"),
                  "false_of_asked_class_and_colour": rr.get("false_of_asked_class_and_colour"),
                  "ram": _summary(os.path.join(dd, "summary.txt"))},
        "hexapod": None if h is None else {
            "result": chain.get("result"), "why": chain.get("why"), "phases": chain.get("phases"),
            "sim_s": h.get("hexapod_sim_s"), "wall_s": h.get("hexapod_wall_s"), "rtf": h.get("rtf"),
            "servo": chain.get("servo"), "routes": {k: {kk: v[kk] for kk in v if kk != "pts"} for k, v in (chain.get("routes") or {}).items()},
            "max_slip_m": h.get("max_slip_m"), "slip_samples": len(chain.get("slip") or []),
            "walk": {k: v for k, v in (chain.get("walk") or {}).items() if k != "rows"} or None,   # §12.19 carry walk
            "held_check": chain.get("held_check"), "put_down_check": chain.get("put_down_check"),
            "own_estimate_xy": chain.get("own_estimate_xy"),
            "target_final": tf, "others_moved_m": h.get("others_moved_m"),
            "min_wall_clearance_truth_m": h.get("min_wall_clearance_truth_m"), "teleports": h.get("teleports"),
            "door_crossings": h.get("door_crossings"),
            "door_scans": scan_vs_truth((chain.get("door_scans") or []) + ((chain.get("walk") or {}).get("doors") or [])),
            "events": chain.get("events"), "ram": _summary(os.path.join(hd, "summary.txt"))},
        "sim_total_s": round(sim_total, 1), "objects_moved_max_m": round(moved, 3),
    }


if __name__ == "__main__":
    import sys
    print(json.dumps(report(sys.argv[1]), indent=1, default=str))
