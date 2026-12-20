"""Doors as passage edges (flag door_passage_edges; user 2026-12-20, option c after explore run 6, INC-2026-12-20-13).

Explore run 6: with an exact map, the 0.1 m mission map left a 1.0 m door only 0.8 m of free cells, the cell centres
exactly wall_clearance_m from the centre line, so the planner closed doors A-B and B-C and found no path home.

Here a door is NOT planned through its throat. The open-space planner keeps its full clearance everywhere (no reduced
clearance, no throat carving) and the throat cells are blocked for it. Each door becomes one edge of the search
graph, from its approach point (door_approach_m before the centre on the normal) to its exit point (the same past it),
flown in the door-crossing mode: approach -> live-scan measurement + realign (door_scan.DoorGate) -> centre -> exit.

  find_doors(fine_map, u)        all doors in the map (not only along a path)
  open_space_mask(g, mask, doors) mask + the door throats blocked
  portals(g, mask, doors, u)     door edges whose two end points are on the open-space mask and whose line through
                                 the door passes the door-crossing check (known free, no wall within
                                 door_cross_clear_m); closed doors and doors whose far side is not mapped get none
  portal_links(g, portals)       {cell: [(cell, cost)]} for grid.dijkstra / grid.astar
  plan_through_doors(...)        tagged waypoints (approach / door / exit as Flight expects) or None
"""
from __future__ import annotations

import math

from skyfetch_core import grid as G
from skyfetch_core.doors import Doorway, _cross_ok, _point, find_doorways
from skyfetch_core.planner import nearest_passable

JAMB_WALL_M = 0.3          # a jamb is a wall end: the occupied run continues at least this far in line
THROAT_MAX_DEPTH_M = 0.4   # a door throat is thin (wall thickness 0.1 m + map blur); deeper narrow runs are corridors


def _runs(cells, w, h, axis):
    """For every FREE / UNKNOWN cell: (free run length in cells between two OCC cells along axis, i0, i1) or None.
    axis 0 = along x (row), 1 = along y (column)."""
    out = [None] * (w * h)
    outer, inner = (h, w) if axis == 0 else (w, h)
    for o in range(outer):
        idx = [(o * w + i) if axis == 0 else (i * w + o) for i in range(inner)]
        last_occ = None
        start = 0
        while start < inner:
            if cells[idx[start]] == G.OCC:
                last_occ = start
                start += 1
                continue
            end = start
            while end < inner and cells[idx[end]] != G.OCC:
                end += 1
            if last_occ is not None and end < inner:             # bounded on both sides by OCC
                for i in range(start, end):
                    out[idx[i]] = (end - start, start - 1, end)
            start = end
    return out


def _wall_continues(cells, w, h, ix, iy, dx, dy, n):
    """OCC cells continue n cells from (ix, iy) in direction (dx, dy) (allowing a 1-cell sideways wobble)."""
    for k in range(1, n + 1):
        jx, jy = ix + dx * k, iy + dy * k
        ok = False
        for s in (-1, 0, 1):
            ax, ay = (jx, jy + s) if dx else (jx + s, jy)
            if 0 <= ax < w and 0 <= ay < h and cells[ay * w + ax] == G.OCC:
                ok = True
                break
        if not ok:
            return False
    return True


def find_doors(fg: G.Grid, u: dict) -> list[Doorway]:
    """Doors in the whole map fg (the fine SLAM map). Axis-aligned walls only (a door in a diagonal wall is not
    found: never crossed = fails safe)."""
    lo, hi = u.get("door_min_width_m", 0.8), u["door_narrow_m"]
    need = max(1, int(round(JAMB_WALL_M / fg.res)))
    cells, w, h = fg.cells, fg.w, fg.h
    throat = {}                                               # cell -> passage axis (1 = travel along y)
    for axis in (0, 1):
        runs = _runs(cells, w, h, axis)
        for k, r in enumerate(runs):
            if r is None or cells[k] != G.FREE:
                continue
            L = r[0] * fg.res
            if not lo - 2 * fg.res <= L <= hi:
                continue
            ix, iy = k % w, k // w
            if axis == 0:
                a, b = (r[1], iy), (r[2], iy)
                if not (_wall_continues(cells, w, h, a[0], a[1], -1, 0, need)
                        and _wall_continues(cells, w, h, b[0], b[1], 1, 0, need)):
                    continue
            else:
                a, b = (ix, r[1]), (ix, r[2])
                if not (_wall_continues(cells, w, h, a[0], a[1], 0, -1, need)
                        and _wall_continues(cells, w, h, b[0], b[1], 0, 1, need)):
                    continue
            throat[k] = 1 if axis == 0 else 0
    doors, seen = [], set()
    for k0 in throat:
        if k0 in seen:
            continue
        comp, stack = [], [k0]
        seen.add(k0)
        while stack:
            k = stack.pop()
            comp.append(k)
            x, y = k % w, k // w
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                j = (y + dy) * w + x + dx
                if 0 <= x + dx < w and 0 <= y + dy < h and j in throat and j not in seen \
                        and throat[j] == throat[k0]:
                    seen.add(j)
                    stack.append(j)
        pts = [fg.to_world(k % w, k // w) for k in comp]
        axis = throat[k0]
        along = [p[1] for p in pts] if axis == 1 else [p[0] for p in pts]
        if max(along) - min(along) > THROAT_MAX_DEPTH_M:
            continue
        cx, cy = sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
        n = (0.0, 1.0) if axis == 1 else (1.0, 0.0)
        path = [(cx - n[0] * 0.6, cy - n[1] * 0.6), (cx + n[0] * 0.6, cy + n[1] * 0.6)]
        found = [d for d in find_doorways(fg, path, hi) if lo <= d.width <= hi]
        if not found:
            continue
        d = min(found, key=lambda d: math.dist(d.centre, (cx, cy)))
        if any(math.dist(d.centre, e.centre) < hi / 2 for e in doors):
            continue
        doors.append(d)
    return doors


def open_space_mask(g: G.Grid, mask: list[bool], doors: list[Doorway], half_m: float | None = None) -> list[bool]:
    """mask with every door throat blocked (a disc of half the door width + one cell around each centre), so the
    open-space planner never passes a door: doors are crossed only through their edge (door-crossing mode)."""
    out = list(mask)
    for d in doors:
        r = (half_m if half_m is not None else d.width / 2 + g.res) / g.res
        cx, cy = g.to_cell(*d.centre)
        for dx, dy in G.disk(r):
            if g.inside(cx + dx, cy + dy):
                out[(cy + dy) * g.w + cx + dx] = True
    return out


def portals(g: G.Grid, mask: list[bool], doors: list[Doorway], u: dict, closed=()) -> list[dict]:
    """Door edges {"a", "b", "centre", "normal" (a -> b), "width"}: a and b on the open-space mask, the straight
    line a -> centre -> b passing the door-crossing check. No edge for a closed door (within door_narrow_m / 2 of a
    closed centre) or when an end point cannot be placed (e.g. the far side not mapped yet)."""
    near_occ = G.blocked_mask(g, u.get("door_cross_clear_m", 0.38), False)
    L, Lmin, Emin = u["door_approach_m"], u.get("door_approach_min_m", u["door_approach_m"]), \
        u.get("door_exit_min_m", u["door_approach_m"])
    out = []
    for d in doors:
        if any(math.dist(d.centre, c) < u["door_narrow_m"] / 2 for c in closed):
            continue
        c, n = d.centre, d.normal
        a = _point(g, mask, near_occ, c, n, -1.0, L, max(Lmin, Emin))
        b = _point(g, mask, near_occ, c, n, +1.0, L, max(Lmin, Emin))
        if a is None or b is None:
            continue
        out.append({"a": a, "b": b, "centre": c, "normal": n, "width": d.width})
    return out


def _octile(g, p, q):
    dx, dy = abs(p[0] - q[0]), abs(p[1] - q[1])
    return (max(dx, dy) + (G.SQRT2 - 1) * min(dx, dy)) * g.res


def portal_links(g: G.Grid, ps: list[dict]) -> dict:
    links: dict = {}
    for p in ps:
        ca, cb = g.to_cell(*p["a"]), g.to_cell(*p["b"])
        cost = max(math.dist(p["a"], p["b"]), _octile(g, ca, cb))
        ka, kb = ca[1] * g.w + ca[0], cb[1] * g.w + cb[0]
        links.setdefault(ka, []).append((kb, cost))
        links.setdefault(kb, []).append((ka, cost))
    return links


def _leg_points(g, mask, cells, start_xy, end_xy):
    """Smoothed open-space leg over cells, starting at start_xy and ending exactly at end_xy."""
    pts = G.smooth(g, mask, cells, start_xy)
    if end_xy is not None and math.dist(pts[-1], end_xy) > 1e-6:
        if len(pts) > 1 and G.line_clear(g, mask, pts[-2], end_xy):
            pts[-1] = end_xy
        else:
            pts.append(end_xy)
    return pts


def escape_start(g: G.Grid, mask: list[bool], xy, u: dict):
    """The point to plan from: xy itself when its cell is passable; else the nearest passable cell centre within
    start_escape_max_m whose straight line from xy crosses no occupied cell; None if there is none.
    (Explore run 7: the LOOK turn drifted the drone 0.11 m into the clearance band next to a door; A* could not
    leave the start cell, INC-2026-12-20-14.)"""
    ix, iy = g.to_cell(*xy)
    if not g.inside(ix, iy):
        return None
    if not mask[iy * g.w + ix]:
        return tuple(xy)
    rmax = u.get("start_escape_max_m", 0.3)
    r = int(math.ceil(rmax / g.res)) + 1
    occ = [v == G.OCC for v in g.cells]
    cands = []
    for dx in range(-r, r + 1):
        for dy in range(-r, r + 1):
            jx, jy = ix + dx, iy + dy
            if not g.inside(jx, jy) or mask[jy * g.w + jx]:
                continue
            p = g.to_world(jx, jy)
            dist = math.dist(p, xy)
            if dist <= rmax + 1e-9:
                cands.append((dist, p))
    for _, p in sorted(cands):
        if G.line_clear(g, occ, tuple(xy), p):
            return p
    return None


def plan_through_doors(g: G.Grid, mask: list[bool], start_xy, goal_xy, ps: list[dict], u: dict, snap_m: float = 0.3):
    """-> (waypoints, used) or (None, []). Waypoints: plain (x, y) on open-space legs; each door edge as
    (approach, None, align_tol, "approach", door), (centre, cross_speed, None, "door"), (exit, cross_speed, None,
    "exit") with door = {"centre", "normal" (direction of travel), "width"}."""
    goal = nearest_passable(g, mask, goal_xy, snap_m)
    origin = tuple(start_xy)
    esc = escape_start(g, mask, origin, u)
    if goal is None or esc is None:
        return None, []
    start_xy = esc                                              # == origin unless the start is inside the band
    start = g.to_cell(*start_xy)
    b = list(mask)
    b[start[1] * g.w + start[0]] = False
    links = portal_links(g, ps)
    cells = G.astar(g, b, start, goal, links)
    if cells is None:
        return None, []
    ends = {}
    for p in ps:
        ka, kb = g.to_cell(*p["a"]), g.to_cell(*p["b"])
        ends[(ka, kb)] = (p, +1)
        ends[(kb, ka)] = (p, -1)
    v, tol = u["door_cross_speed_mps"], u["door_align_tol_m"]
    out, used, seg, cur = [], [], [cells[0]], tuple(start_xy)
    for c0, c1 in zip(cells, cells[1:]):
        if max(abs(c1[0] - c0[0]), abs(c1[1] - c0[1])) <= 1:
            seg.append(c1)
            continue
        p, sgn = ends[(c0, c1)]
        a, e = (p["a"], p["b"]) if sgn > 0 else (p["b"], p["a"])
        n = p["normal"] if sgn > 0 else (-p["normal"][0], -p["normal"][1])
        leg = _leg_points(g, b, seg, cur, a)
        out += leg[:-1] if out else leg[:-1]
        door = {"centre": p["centre"], "normal": n, "width": p["width"]}
        out.append((a[0], a[1], None, tol, "approach", door))
        out.append((p["centre"][0], p["centre"][1], v, None, "door"))
        out.append((e[0], e[1], v, None, "exit"))
        used.append(door)
        seg, cur = [c1], e
    leg = _leg_points(g, b, seg, cur, None if goal_xy is None else g.to_world(*goal))
    out += leg if not out else leg[1:]
    if not out or out[0][:2] != tuple(start_xy):
        out.insert(0, tuple(start_xy))
    if out[0][:2] != origin:
        out.insert(0, origin)                                   # the straight escape move comes first
    return out, used
