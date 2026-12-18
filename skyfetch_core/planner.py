"""Path planning on a 2D grid for the drone and the hexapod (A*, clearance from walls, keep-out discs)."""
from __future__ import annotations

import math

from skyfetch_core import grid as G


def nearest_passable(g: G.Grid, blocked, xy, max_m: float = 0.6):
    cx, cy = g.to_cell(*xy)
    r = int(max_m / g.res)
    best, bd = None, math.inf
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            jx, jy = cx + dx, cy + dy
            if g.inside(jx, jy) and not blocked[jy * g.w + jx]:
                d = dx * dx + dy * dy
                if d < bd:
                    best, bd = (jx, jy), d
    return best


def plan(g: G.Grid, start_xy, goal_xy, clearance_m: float, discs=(), unknown_blocked: bool = True,
         blocked=None, snap_m: float = 0.3):
    """Waypoints (x, y) from start to goal (goal snapped to a passable cell within snap_m), or None."""
    blocked = blocked if blocked is not None else G.blocked_mask(g, clearance_m, unknown_blocked, discs)
    start = g.to_cell(*start_xy)
    goal = nearest_passable(g, blocked, goal_xy, snap_m)
    if goal is None or not g.inside(*start):
        return None
    b = list(blocked)
    b[start[1] * g.w + start[0]] = False          # we are already here, even if inside a margin
    cells = G.astar(g, b, start, goal)
    if cells is None:
        return None
    pts = G.smooth(g, b, cells, start_xy)
    if len(pts) == 1:
        pts.append(g.to_world(*goal))
    return pts


def path_length(pts) -> float:
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
