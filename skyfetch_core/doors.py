"""Door crossing for the drone (flag door_align_crossing; user 2026-12-20: change the flight, not the world).

The drone knows only its own map, so a door is found from the map: a sample on the planned path where the free width,
measured through the sample in its narrowest direction, is below door_narrow_m (walls -> only near a wall gap).
The door centre is the midpoint of the two jamb hits; the door normal is perpendicular to the jamb line, pointing
along the travel. The path is then rebuilt as
    start -(planner)-> approach (door_approach_m before the centre on the normal; there Flight's gate measures the
                       door in the live scan and realigns on that centreline: skyfetch_core/door_scan.py)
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
    """Doors along the path, in path order. Detections closer than narrow_m / 2 are ONE door (merged: mean centre,
    mean normal, min width): a noisy SLAM map can split one door's narrow stretch in two (INC-2026-12-20-07)."""
    return _merge(_detect(g, pts, narrow_m), narrow_m / 2)


def _merge(doors: list[Doorway], within_m: float) -> list[Doorway]:
    out: list[list[Doorway]] = []
    for d in doors:
        if out and math.dist(out[-1][-1].centre, d.centre) < within_m:
            out[-1].append(d)
        else:
            out.append([d])
    merged = []
    for grp in out:
        n = len(grp)
        cx, cy = sum(d.centre[0] for d in grp) / n, sum(d.centre[1] for d in grp) / n
        nx, ny = sum(d.normal[0] for d in grp), sum(d.normal[1] for d in grp)
        k = math.hypot(nx, ny) or 1.0
        merged.append(Doorway((round(cx, 4), round(cy, 4)), (nx / k, ny / k), min(d.width for d in grp)))
    return merged


def _detect(g: G.Grid, pts, narrow_m: float) -> list[Doorway]:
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


def _fail(pts, report, why: str, centre=None):
    """report gets {"centre": the door's centre or None, "why"}: the mission closes that door for this plan."""
    if report is not None:
        report.append({"centre": centre, "why": why})
    return pts, []


def _cross_ok(g: G.Grid, near_occ, c, p) -> bool:
    """The straight line p -> c: every sample on a KNOWN free cell with no wall cell within door_cross_clear_m."""
    L = math.dist(c, p)
    n = max(1, int(L / (g.res / 2)))
    for i in range(n + 1):
        q = (p[0] + (c[0] - p[0]) * i / n, p[1] + (c[1] - p[1]) * i / n)
        ix, iy = g.to_cell(*q)
        if not g.inside(ix, iy) or g.get(ix, iy) != G.FREE or near_occ[iy * g.w + ix]:
            return False
    return True


def _point(g, blocked, near_occ, c, n, sign, L, Lmin, step=0.05):
    """The farthest point c + sign*n*d, d from L down to Lmin, that is passable (full clearance: the planner leg
    starts / ends there) and whose line to c passes _cross_ok. None if no d >= Lmin works. (Explore run 2: walking
    OUT from c stopped at clearance artefacts next to the wall and put the approach on the door centre, INC-10.)"""
    d = L
    while d >= Lmin - 1e-9:
        p = (c[0] + sign * n[0] * d, c[1] + sign * n[1] * d)
        if _passable(g, blocked, p) and _cross_ok(g, near_occ, c, p):
            return p
        d -= step
    return None


def align_path(g: G.Grid, blocked, pts, u: dict, detect_grid: G.Grid | None = None, report: list | None = None):
    """Rebuild a planner path for door crossings. Returns (waypoints, doors); doors = [{"index" of the centre waypoint,
    "centre", "normal", "width"}] (+ "truncated": True when the path now ENDS at that door's approach point because
    the far side is not mapped far enough for an exit: the drone looks through the door and re-plans later).
    Without doors the input path is returned; when a door cannot be planned aligned the input path is returned and
    report gets {"centre", "why"} (the mission must NOT fly it: it closes that door and re-plans).
    detect_grid: a finer map for finding the doors (the SLAM map at its own resolution); legs are planned on g.
    The normal is oriented from the side we come from (not the local path heading, which can point back at the end
    of a path inside a door, INC-10)."""
    pts = [tuple(p[:2]) for p in pts]
    doors = find_doorways(detect_grid if detect_grid is not None else g, pts, u["door_narrow_m"])
    if not doors:
        return pts, []
    clear, L = u["wall_clearance_m"], u["door_approach_m"]
    Lmin, Emin = u.get("door_approach_min_m", L), u.get("door_exit_min_m", L)
    v, tol = u["door_cross_speed_mps"], u["door_align_tol_m"]
    near_occ = G.blocked_mask(g, u.get("door_cross_clear_m", 0.38), False)
    out, info, cur = [pts[0]], [], pts[0]
    for d in doors:
        c, n = d.centre, d.normal
        if (cur[0] - c[0]) * n[0] + (cur[1] - c[1]) * n[1] > 0:
            n = (-n[0], -n[1])
        if not _passable(g, blocked, c) and not _cross_ok(g, near_occ, c, c):
            return _fail(pts, report, f"door centre {c} not passable", c)
        a = _point(g, blocked, near_occ, c, n, -1.0, L, Lmin)
        if a is None:
            return _fail(pts, report, f"no approach point >= {Lmin} m for door {c}", c)
        leg = _leg(g, blocked, clear, cur, a)
        if leg is None:
            return _fail(pts, report, f"no leg to the approach of door {c}", c)
        b = _point(g, blocked, near_occ, c, n, +1.0, L, Emin)
        door = {"centre": c, "normal": n, "width": d.width}
        if b is None:                                   # far side not mapped: stop at the approach point, no entry
            out += leg[1:-1]
            out.append((a[0], a[1]))
            info.append({"index": len(out), "centre": c, "normal": n, "width": d.width, "truncated": True})
            return out, info
        out += leg[1:-1]
        out.append((a[0], a[1], None, tol, "approach", door))
        out.append((c[0], c[1], v, None, "door"))
        info.append({"index": len(out) - 1, "centre": c, "normal": n, "width": d.width})
        out.append((b[0], b[1], v, None, "exit"))
        cur = b
    leg = _leg(g, blocked, clear, cur, pts[-1])
    if leg is None:
        return _fail(pts, report, "no leg from the last exit to the goal")
    out += leg[1:]
    return out, info
