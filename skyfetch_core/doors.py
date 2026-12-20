"""Door crossing for the drone (flag door_align_crossing; user 2026-12-20: change the flight, not the world).

The drone knows only its own map, so a door is found from the map: a sample on the planned path where the free width,
measured through the sample in its narrowest direction, is below door_narrow_m (walls -> only near a wall gap).
The door centre is the midpoint of the two jamb hits; the door normal is perpendicular to the jamb line, pointing
along the travel. The path is then rebuilt as
    start -(planner)-> approach (door_approach_m before the centre on the normal; Flight waits there until aligned)
          -> centre -> exit (door_approach_m past it)   [both at door_cross_speed_mps]   -(planner)-> next door / goal
Approach / exit points are shortened to the farthest passable point when the map does not allow the full distance.

Waypoints are tuples (x, y[, speed_mps, align_tol_m, tag]): see Flight.follow.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from skyfetch_core import grid as G
from skyfetch_core.planner import plan


@dataclass
class Doorway:
    centre: tuple
    normal: tuple          # unit vector across the door, along the travel
    width: float


def _extent(g: G.Grid, x: float, y: float, ang: float, max_m: float, step: float) -> float:
    """Distance from (x, y) along ang to the edge of the first OCC cell (max_m if none). Unknown is not a wall."""
    c, s = math.cos(ang), math.sin(ang)
    d = 0.0
    while d < max_m:
        d += step
        if g.get(*g.to_cell(x + c * d, y + s * d)) == G.OCC:
            return d - step / 2
    return max_m


def _min_width(g: G.Grid, x: float, y: float, cap: float, angles, step: float):
    best = (math.inf, 0.0)
    for a in angles:
        w = _extent(g, x, y, a, cap, step) + _extent(g, x, y, a + math.pi, cap, step)
        if w < best[0]:
            best = (w, a)
    return best


def _samples(pts, step: float):
    """(x, y, heading) every `step` m along the polyline."""
    out = []
    for (ax, ay), (bx, by) in zip([p[:2] for p in pts], [p[:2] for p in pts[1:]]):
        L = math.hypot(bx - ax, by - ay)
        if L < 1e-9:
            continue
        h = math.atan2(by - ay, bx - ax)
        n = max(1, int(L / step))
        for i in range(n):
            out.append((ax + (bx - ax) * i / n, ay + (by - ay) * i / n, h))
    if len(pts) >= 2 and out:
        out.append((pts[-1][0], pts[-1][1], out[-1][2]))
    return out


def find_doorways(g: G.Grid, pts, narrow_m: float) -> list[Doorway]:
    if len(pts) < 2:
        return []
    cap = narrow_m                                   # any side longer than this already makes the gap "not narrow"
    coarse = [math.pi * k / 18 for k in range(18)]   # 10 deg
    fine_step = g.res / 10
    narrow = []                                      # (index, x, y, heading, width, angle)
    samples = _samples(pts, g.res)
    for i, (x, y, h) in enumerate(samples):
        w, a = _min_width(g, x, y, cap, coarse, g.res / 4)
        if w < narrow_m:
            narrow.append((i, x, y, h, w, a))
    groups, cur = [], []
    for s in narrow:
        if cur and s[0] != cur[-1][0] + 1:
            groups.append(cur)
            cur = []
        cur.append(s)
    if cur:
        groups.append(cur)
    out = []
    for grp in groups:
        # the narrow stretch is symmetric about the wall: its middle is on the wall's centre line (every sample
        # inside the wall thickness has the same width, so the narrowest sample would not be)
        x, y, h = (grp[0][1] + grp[-1][1]) / 2, (grp[0][2] + grp[-1][2]) / 2, grp[len(grp) // 2][3]
        a0 = min(grp, key=lambda s: s[4])[5]
        ws = [(_extent(g, x, y, a0 + math.radians(d), cap, fine_step)
               + _extent(g, x, y, a0 + math.radians(d) + math.pi, cap, fine_step), d) for d in range(-10, 11)]
        wmin = min(w for w, _ in ws)
        ties = [d for w, d in ws if w <= wmin + fine_step]                # 1 deg refine, ties averaged
        a = a0 + math.radians(sum(ties) / len(ties))
        e1 = _extent(g, x, y, a, cap, fine_step)
        e2 = _extent(g, x, y, a + math.pi, cap, fine_step)
        c = (x + math.cos(a) * (e1 - e2) / 2, y + math.sin(a) * (e1 - e2) / 2)
        n = (-math.sin(a), math.cos(a))
        if n[0] * math.cos(h) + n[1] * math.sin(h) < 0:
            n = (-n[0], -n[1])
        out.append(Doorway((round(c[0], 4), round(c[1], 4)), n, round(e1 + e2, 4)))
    return out


def _passable(g: G.Grid, blocked, p) -> bool:
    ix, iy = g.to_cell(*p)
    return g.inside(ix, iy) and not blocked[iy * g.w + ix]


def _along(g: G.Grid, blocked, c, n, sign: float, dist_m: float):
    """Farthest point <= dist_m from c along sign*n whose whole segment from c is passable (None if not even c)."""
    step = g.res / 2
    best, d = None, 0.0
    while d <= dist_m + 1e-9:
        p = (c[0] + sign * n[0] * d, c[1] + sign * n[1] * d)
        if not _passable(g, blocked, p):
            break
        best = p
        d += step
    if best is not None and dist_m - math.dist(best, c) < step:   # exact distance when the full length is free
        p = (c[0] + sign * n[0] * dist_m, c[1] + sign * n[1] * dist_m)
        if _passable(g, blocked, p):
            best = p
    return best


def _leg(g, blocked, clear, a, b):
    """Planner path a -> b ending exactly at b (b must be passable)."""
    if math.dist(a, b) < 1e-6:
        return [a]
    if G.line_clear(g, blocked, a, b):
        return [a, b]
    pts = plan(g, a, b, clear, blocked=blocked, snap_m=0.0)
    if pts is None or not G.line_clear(g, blocked, pts[-2] if len(pts) > 1 else a, b):
        return None
    return list(pts[:-1]) + [b]


def align_path(g: G.Grid, blocked, pts, u: dict):
    """Rebuild a planner path for door crossings. Returns (waypoints, doors); doors = [{"index" of the centre waypoint,
    "centre", "normal", "width"}]. Without doors (or when a leg cannot be planned) the input path is returned."""
    pts = [tuple(p[:2]) for p in pts]
    doors = find_doorways(g, pts, u["door_narrow_m"])
    if not doors:
        return pts, []
    clear, L = u["wall_clearance_m"], u["door_approach_m"]
    v, tol = u["door_cross_speed_mps"], u["door_align_tol_m"]
    out, info, cur = [pts[0]], [], pts[0]
    for d in doors:
        if not _passable(g, blocked, d.centre):
            return pts, []
        a = _along(g, blocked, d.centre, d.normal, -1.0, L)
        b = _along(g, blocked, d.centre, d.normal, +1.0, L)
        leg = _leg(g, blocked, clear, cur, a)
        if leg is None:
            return pts, []
        out += leg[1:-1]
        out.append((a[0], a[1], None, tol, "approach"))
        out.append((d.centre[0], d.centre[1], v, None, "door"))
        info.append({"index": len(out) - 1, "centre": d.centre, "normal": d.normal, "width": d.width})
        out.append((b[0], b[1], v, None, "exit"))
        cur = b
    leg = _leg(g, blocked, clear, cur, pts[-1])
    if leg is None:
        return pts, []
    out += leg[1:]
    return out, info
