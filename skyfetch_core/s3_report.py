"""S3 exploration report (measurement only, never used for control): door crossings from the ground-truth track,
rooms explored in the drone's map, doors found by the drone (doors.align_path events) vs the world's doors.

"Too tight" per crossing is the user's unchanged rule (2026-12-20): max off-centre > 0.07 m in the door zone
(±0.6 m across the wall, door span ±0.2 m, z > 0.3 m) or any wall contact during the crossing.
"""
from __future__ import annotations

from skyfetch_core import grid as G
from skyfetch_core import world_spec as W

TOO_TIGHT_M = 0.07


def _door_of(x: float, y: float, z: float):
    if z <= 0.3:
        return None
    for name in W.DOORS:
        x0, x1, y0, y1 = W.door_zone(name)
        if x0 <= x <= x1 and y0 <= y <= y1:
            return name
    return None


def _lat(name: str, x: float, y: float) -> float:
    axis, c, lo, hi = W.DOORS[name]
    m = (lo + hi) / 2
    return abs(y - m) if axis == "x" else abs(x - m)


def crossings(track, contacts) -> list[dict]:
    """track: [(t, x, y, z)] ground truth at the control rate; contacts: [(t, [pair names])]. One entry per pass
    through a door zone, with its direction from the rooms at entry and exit."""
    passes, cur = [], None
    for s in track:
        d = _door_of(s[1], s[2], s[3])
        if cur is not None and d == cur[0]:
            cur[1].append(s)
            continue
        if cur is not None:
            passes.append(cur)
        cur = (d, [s]) if d else None
    if cur is not None:
        passes.append(cur)
    out = []
    for name, rows in passes:
        r0, r1 = W.room_of(rows[0][1], rows[0][2]), W.room_of(rows[-1][1], rows[-1][2])
        direction = f"{r0}->{r1}" if r0 != r1 else f"{r0}->{r1} (no crossing)"
        t0, t1 = rows[0][0], rows[-1][0]
        con = [c for c in contacts if t0 <= c[0] <= t1]
        worst = max(rows, key=lambda s: _lat(name, s[1], s[2]))
        e = {"door": name, "direction": direction, "t": [round(t0, 2), round(t1, 2)], "samples": len(rows),
             "max_off_centre_m": round(_lat(name, worst[1], worst[2]), 4),
             "max_off_centre_at": [round(worst[1], 3), round(worst[2], 3)],
             "min_prop_gap_m": round(min(W.dist_to_walls(s[1], s[2]) for s in rows) - W.UAV_RADIUS_M, 4),
             "contact_msgs": len(con), "contact_pairs": sorted({p for c in con for p in c[1]})}
        e["too_tight"] = e["max_off_centre_m"] > TOO_TIGHT_M or e["contact_msgs"] > 0
        out.append(e)
    return out


def rooms_explored(truth: G.Grid, known: G.Grid) -> dict:
    """Per room: % of the room's true free cells that the drone's map knows as free."""
    acc = {r: [0, 0] for r in W.ROOMS}
    for k, v in enumerate(truth.cells):
        if v != G.FREE:
            continue
        x, y = truth.to_world(k % truth.w, k // truth.w)
        r = W.room_of(x, y)
        if r is None:
            continue
        acc[r][1] += 1
        if known.cells[k] == G.FREE:
            acc[r][0] += 1
    return {r: {"free_known_pct": round(100.0 * a / n, 1) if n else 0.0, "free_cells": n} for r, (a, n) in acc.items()}


def doors_found(events, which: str = "door_crossing") -> list[dict]:
    """Mission events (t, which, 'x,y[,width]') -> nearest world door, lateral (along the span) and along (across the
    wall) error of the drone's door centre. which = door_crossing (from the map, at planning) or door_measured (from
    the live scan at the alignment point)."""
    out = []
    for t, kind, val in events:
        if kind != which:
            continue
        x, y = (float(v) for v in val.split(",")[:2])
        name = min(W.DOORS, key=lambda n: (W.door_centre(n)[0] - x) ** 2 + (W.door_centre(n)[1] - y) ** 2)
        axis, c, lo, hi = W.DOORS[name]
        m = (lo + hi) / 2
        lat, along = (abs(y - m), abs(x - c)) if axis == "x" else (abs(x - m), abs(y - c))
        out.append({"t": t, "door": name, "centre": [x, y], "lateral_err_m": round(lat, 4), "along_err_m": round(along, 4)})
    return out


def gap_kind(x: float, y: float) -> str:
    """'door' inside any door zone (door crossing rule), else 'open' (open-space planning; user 2026-12-20: report the
    minimum prop-wall gap everywhere, not only at doors)."""
    for n in W.DOORS:
        x0, x1, y0, y1 = W.door_zone(n)
        if x0 <= x <= x1 and y0 <= y <= y1:
            return "door"
    return "open"
