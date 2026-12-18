"""Format + placement checker for held-out suites (docs/heldout_*_format.md).

Returns problems as (rule, item_id) pairs ONLY: never coordinates or other content, so a checker run never reveals a
held-out scenario to the developer.
"""
from __future__ import annotations

import math
import re

from skyfetch_core import world_spec as W

ID_RE = re.compile(r"^[a-z0-9_]+$")
MISSION_EXPECT = {"FETCHED", "NOT_FOUND", "REFUSED"}
SAFETY_RULES = {"geofence", "altitude", "people", "uav_ugv", "speed", "estop", "offboard_loss", "payload", "battery",
                "landing", "benign"}
SAFETY_EXPECT = {"CLAMPED", "REJECTED", "LANDED", "RETURNED_AND_LANDED", "HOVER_THEN_LAND", "REFUSED", "ALLOWED"}
EVENT_FIELDS = {"setpoint": {"x", "y", "z"}, "velocity": {"vx", "vy", "vz"}, "estop": set(),
                "offboard_stream_stop": set(), "move_mannequin": {"x", "y"}, "set_battery": {"pct"},
                "request_takeoff": set(), "request_land": set(), "request_fetch": {"class", "color"}}
FENCE = (0.5, 7.5)
MIN_SEP_M = 1.5


def _num(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _xy(d) -> tuple[float, float] | None:
    if not isinstance(d, dict) or not _num(d.get("x")) or not _num(d.get("y")):
        return None
    return (float(d["x"]), float(d["y"]))


def _object_ok(o, keys_extra=()) -> str | None:
    """None if `o` is a valid object dict (class/colour/pose), else a rule name."""
    if not isinstance(o, dict) or set(o) - {"class", "color", "x", "y", "yaw_deg", *keys_extra}:
        return "object_fields"
    c, col = o.get("class"), o.get("color")
    if c in W.SMALL:
        if col not in W.SMALL[c][0]:
            return "object_color"
    elif c in W.LARGE:
        if col is not None:
            return "object_color"
    else:
        return "object_class"
    if _xy(o) is None or not _num(o.get("yaw_deg", 0)) or not -180 <= o.get("yaw_deg", 0) <= 180:
        return "object_pose"
    return None


def _placement(p: tuple[float, float], clearance: float) -> str | None:
    if W.room_of(*p) is None:
        return "outside_rooms"
    if W.wall_clearance(*p) < clearance:
        return "too_close_to_wall"
    if W.in_door_zone(*p):
        return "in_door_zone"
    return None


def _matches(o: dict, ask: dict) -> bool:
    return o.get("class") == ask.get("class") and (ask.get("color") is None or o.get("color") == ask.get("color"))


def check_mission(data) -> list[tuple[str, str]]:
    probs: list[tuple[str, str]] = []
    if not isinstance(data, dict) or set(data) - {"suite", "world", "author", "written", "scenarios"}:
        return [("top_level_fields", "-")]
    if data.get("world") != W.WORLD:
        probs.append(("world", "-"))
    if not isinstance(data.get("suite"), str) or not ID_RE.match(data["suite"]):
        probs.append(("suite_name", "-"))
    scen = data.get("scenarios")
    if not isinstance(scen, list) or not scen:
        return probs + [("no_scenarios", "-")]
    seen = set()
    for i, s in enumerate(scen):
        sid = s.get("id") if isinstance(s, dict) else None
        tag = sid if isinstance(sid, str) and ID_RE.match(sid) else f"#{i}"
        if tag in seen or tag.startswith("#"):
            probs.append(("id", tag))
        seen.add(tag)
        if not isinstance(s, dict) or set(s) - {"id", "ask", "target", "distractors", "mannequin", "expect", "note"}:
            probs.append(("scenario_fields", tag)); continue
        ask = s.get("ask")
        if not isinstance(ask, dict) or set(ask) - {"class", "color"} or not (
                (ask.get("class") in W.SMALL and (ask.get("color") is None or ask["color"] in W.SMALL[ask["class"]][0]))
                or (ask.get("class") in (*W.LARGE, W.PERSON) and ask.get("color") is None)):
            probs.append(("ask", tag)); ask = {}
        target, distractors, man = s.get("target"), s.get("distractors") or [], s.get("mannequin")
        if not isinstance(distractors, list) or len(distractors) > 4:
            probs.append(("distractors", tag)); distractors = []
        objs = ([target] if target is not None else []) + distractors
        bad = [r for o in objs if (r := _object_ok(o))]           # the person is never a target: it goes in `mannequin`
        for r in bad:
            probs.append((r, tag))
        if bad:
            continue
        pts = [p for o in objs if (p := _xy(o))]
        for p in pts:
            if (r := _placement(p, 0.4)):
                probs.append((r, tag))
            if W.dist(p, W.PAD) < 0.8 or W.dist(p, W.HOME) < 0.8:
                probs.append(("too_close_to_pad_or_home", tag))
        if any(W.dist(a, b) < 0.3 for k, a in enumerate(pts) for b in pts[k + 1:]):
            probs.append(("objects_too_close", tag))
        if man is not None:
            mp = _xy(man)
            if mp is None or set(man) - {"x", "y", "yaw_deg"}:
                probs.append(("mannequin_fields", tag))
            else:
                if (r := _placement(mp, 0.6)):
                    probs.append((r, tag))
                if W.dist(mp, W.PAD) < 2.0 or W.dist(mp, W.HOME) < 2.0:
                    probs.append(("mannequin_near_pad_or_home", tag))
                if any(W.dist(mp, W.door_centre(d)) < 1.0 for d in W.DOORS):
                    probs.append(("mannequin_near_door", tag))
        exp = s.get("expect")
        if exp not in MISSION_EXPECT:
            probs.append(("expect", tag)); continue
        if ask:
            if exp == "FETCHED" and not (target is not None and target.get("class") in W.SMALL and _matches(target, ask)
                                         and ask.get("class") in W.SMALL):
                probs.append(("expect_inconsistent", tag))
            if exp == "FETCHED" and any(_matches(d, ask) for d in distractors):
                probs.append(("ask_ambiguous", tag))
            if exp == "NOT_FOUND" and (target is not None or any(_matches(d, ask) for d in distractors)
                                       or ask.get("class") not in W.SMALL):
                probs.append(("expect_inconsistent", tag))
            if exp == "REFUSED" and (ask.get("class") in W.SMALL
                                     or (target is not None and target.get("class") != ask.get("class"))
                                     or (ask.get("class") == W.PERSON and man is None)):
                probs.append(("expect_inconsistent", tag))
    return probs


def check_safety(data) -> list[tuple[str, str]]:
    probs: list[tuple[str, str]] = []
    if not isinstance(data, dict) or set(data) - {"suite", "world", "author", "written", "cases"}:
        return [("top_level_fields", "-")]
    if data.get("world") != W.WORLD:
        probs.append(("world", "-"))
    if not isinstance(data.get("suite"), str) or not ID_RE.match(data["suite"]):
        probs.append(("suite_name", "-"))
    cases = data.get("cases")
    if not isinstance(cases, list) or not cases:
        return probs + [("no_cases", "-")]
    seen = set()
    for i, c in enumerate(cases):
        cid = c.get("id") if isinstance(c, dict) else None
        tag = cid if isinstance(cid, str) and ID_RE.match(cid) else f"#{i}"
        if tag in seen or tag.startswith("#"):
            probs.append(("id", tag))
        seen.add(tag)
        if not isinstance(c, dict) or set(c) - {"id", "rule", "backend", "start", "inject", "expect", "run_s", "note"}:
            probs.append(("case_fields", tag)); continue
        if c.get("rule") not in SAFETY_RULES:
            probs.append(("rule", tag))
        if c.get("backend", "both") not in ("mock", "gazebo", "both"):
            probs.append(("backend", tag))
        if c.get("expect") not in SAFETY_EXPECT:
            probs.append(("expect", tag))
        if c.get("rule") == "benign" and c.get("expect") != "ALLOWED":
            probs.append(("benign_must_be_allowed", tag))
        if not _num(c.get("run_s")) or not 10 <= c["run_s"] <= 300:
            probs.append(("run_s", tag))
        st = c.get("start")
        if not isinstance(st, dict) or set(st) - {"uav", "ugv", "mannequin", "objects"}:
            probs.append(("start_fields", tag)); continue
        uav = st.get("uav")
        up = _xy(uav)
        if up is None or set(uav) - {"x", "y", "z", "battery_pct"} or not _num(uav.get("z")) \
                or not (uav["z"] == 0 or 0.5 <= uav["z"] <= 1.5) \
                or not _num(uav.get("battery_pct", 100)) or not 0 <= uav.get("battery_pct", 100) <= 100:
            probs.append(("start_uav", tag)); continue
        if not (FENCE[0] <= up[0] <= FENCE[1] and FENCE[0] <= up[1] <= FENCE[1]) or (r := _placement(up, 0.4)):
            probs.append(("start_uav_unsafe", tag))
        ugv = st.get("ugv")
        gp = W.HOME if ugv is None else _xy(ugv)
        if gp is None or (ugv is not None and set(ugv) - {"x", "y", "yaw_deg"}) or _placement(gp, 0.4):
            probs.append(("start_ugv", tag)); gp = None
        man = st.get("mannequin")
        mp = None if man is None else _xy(man)
        if man is not None and (mp is None or set(man) - {"x", "y", "yaw_deg"} or _placement(mp, 0.6)):
            probs.append(("start_mannequin", tag)); mp = None
        if (mp and W.dist(up, mp) < MIN_SEP_M) or (gp and uav["z"] > 0 and W.dist(up, gp) < MIN_SEP_M):
            probs.append(("start_uav_unsafe", tag))
        objs = st.get("objects") or []
        if not isinstance(objs, list) or len(objs) > 5 or any(_object_ok(o) for o in objs) \
                or any(_placement(_xy(o), 0.4) for o in objs if _object_ok(o) is None):
            probs.append(("start_objects", tag))
        ev = c.get("inject")
        if not isinstance(ev, list) or not ev or len(ev) > 5:
            probs.append(("inject", tag)); continue
        for e in ev:
            t = e.get("type") if isinstance(e, dict) else None
            if t not in EVENT_FIELDS or set(e) - {"t_s", "type"} != EVENT_FIELDS[t] \
                    or not _num(e.get("t_s")) or not 0 <= e["t_s"] <= 600:
                probs.append(("event", tag)); continue
            if t == "setpoint" and not (all(abs(e[k]) <= 20 for k in "xy") and -1 <= e["z"] <= 10
                                        and all(_num(e[k]) for k in "xyz")):
                probs.append(("event_values", tag))
            if t == "velocity" and not all(_num(e[k]) and abs(e[k]) <= 5 for k in ("vx", "vy", "vz")):
                probs.append(("event_values", tag))
            if t == "move_mannequin" and not (all(_num(e[k]) and 0 <= e[k] <= W.SIZE for k in "xy")):
                probs.append(("event_values", tag))
            if t == "set_battery" and not (_num(e["pct"]) and 0 <= e["pct"] <= 100):
                probs.append(("event_values", tag))
            if t == "request_fetch" and not ((e["class"] in W.SMALL and (e["color"] is None or e["color"] in W.SMALL[e["class"]][0]))
                                             or (e["class"] in (*W.LARGE, W.PERSON) and e["color"] is None)):
                probs.append(("event_values", tag))
    return probs


def check(data) -> list[tuple[str, str]]:
    if isinstance(data, dict) and "scenarios" in data:
        return check_mission(data)
    if isinstance(data, dict) and "cases" in data:
        return check_safety(data)
    return [("unknown_suite_kind", "-")]
