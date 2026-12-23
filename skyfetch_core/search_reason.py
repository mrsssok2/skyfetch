"""Why a search is incomplete (flag search_blocked_reason, INC-2026-12-23-04: S7 m05 reported SEARCH_INCOMPLETE for
rooms C and D with no reason; the door points sat inside the person / hexapod planning discs).

For every door of the world layout (world_spec, the frozen floor plan): the door centre and its approach / exit points
(door_approach_m on the centreline, door_exit_min_m the shortest allowed exit) are checked against the planning discs
(people: people.min_horizontal_m + keepout.planner_margin_m; hexapod: uav_ugv.min_horizontal_m + margin) and the
crossing limit itself (centre within the hard limit = never crossable). The margins are only read, never changed."""
from __future__ import annotations

import math

from skyfetch_core import world_spec as W


def door_points(name: str, d_m: float):
    axis, c, lo, hi = W.DOORS[name]
    m = (lo + hi) / 2
    if axis == "x":                      # wall x = c: the door is crossed along x
        return (c, m), (c - d_m, m), (c + d_m, m)
    return (m, c), (m, c - d_m), (m, c + d_m)


def door_status(name, people, ugv_xy, scfg, ucfg) -> list[str]:
    pm = scfg["people"]["min_horizontal_m"]
    um = scfg["uav_ugv"]["min_horizontal_m"]
    mg = scfg["keepout"]["planner_margin_m"]
    out = []
    centre, a, b = door_points(name, ucfg["door_approach_m"])
    _, ea, eb = door_points(name, ucfg["door_exit_min_m"])
    who = [("person", p, pm) for p in people or []] + ([("hexapod", ugv_xy, um)] if ugv_xy is not None else [])
    for kind, p, lim in who:
        dc = math.dist(centre, p)
        if dc < lim:
            out.append(f"door {name}: centre {dc:.2f} m from the {kind} (< {lim:.2f} m limit): never crossable")
            continue
        near = min(min(math.dist(a, p), math.dist(ea, p)), min(math.dist(b, p), math.dist(eb, p)))
        worst = [q for q in ((a, ea), (b, eb)) if min(math.dist(q[0], p), math.dist(q[1], p)) < lim + mg]
        if worst:
            out.append(f"door {name}: approach / exit point {near:.2f} m from the {kind} "
                       f"(inside the {lim + mg:.2f} m planning margin)")
    return out


def explain(unreached, people, ugv_xy, scfg, ucfg, found_doors=None) -> dict:
    """room -> list of reasons (one per door into it); 'no blocking margin found' when nothing explains it."""
    res = {}
    for room in unreached:
        rs = []
        for name in W.DOORS:
            if room not in name.split("-"):
                continue
            r = door_status(name, people, ugv_xy, scfg, ucfg)
            if r:
                rs += r
            elif found_doors is not None and name not in found_doors:
                rs.append(f"door {name}: not found on the drone's map")
            else:
                rs.append(f"door {name}: no blocking margin found")
        res[room] = rs
    return res
