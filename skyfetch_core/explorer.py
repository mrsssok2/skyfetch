"""Drone search: camera-coverage views first, lidar frontiers second (frontier idea from gurdy2 gurdy_core/frontier.py).

The lidar maps a room long before the camera has looked at its floor, so a pure frontier explorer would stop too early
for a small object on the floor. Goal = (x, y, heading) that shows the most not-yet-seen known-free floor per metre of
travel; when no view gains enough, go to the nearest reachable frontier; when neither exists the search is complete.
"""
from __future__ import annotations

import math

from skyfetch_core import grid as G
from skyfetch_core.camera import Camera


def footprint_cells(g: G.Grid, cam: Camera, x: float, y: float, z: float, heading: float, step: float | None = None,
                    nrays: int = 7):
    """Cells the camera sees on the floor from (x, y, z) facing `heading`, stopping each ray at an OCC/UNKNOWN cell."""
    offs, a_far, a_near = cam.footprint_rays(nrays)
    if z <= 0.05 or a_far <= 0:
        far = 0.0
    else:
        far = min(z / math.tan(a_far), math.sqrt(max(cam.range_m ** 2 - z * z, 0.0)))
    near = z / math.tan(a_near) if a_near > 0 else 0.0
    step = step or g.res
    out = set()
    for o in offs:
        c, s = math.cos(heading + o), math.sin(heading + o)
        r = 0.0
        while r <= far:
            ix, iy = g.to_cell(x + c * r, y + s * r)
            v = g.get(ix, iy)
            if v != G.FREE:
                break                                          # wall or unknown blocks the view
            if r >= near:
                out.add(iy * g.w + ix)
            r += step
    return out


def frontier_cells(g: G.Grid) -> list[int]:
    out = []
    for iy in range(1, g.h - 1):
        for ix in range(1, g.w - 1):
            k = iy * g.w + ix
            if g.cells[k] == G.FREE and (g.cells[k - 1] == G.UNKNOWN or g.cells[k + 1] == G.UNKNOWN
                                         or g.cells[k - g.w] == G.UNKNOWN or g.cells[k + g.w] == G.UNKNOWN):
                out.append(k)
    return out


class Explorer:
    def __init__(self, cam: Camera, alt_m: float, lattice_m: float = 0.8, headings: int = 8, min_gain_cells: int = 12,
                 travel_weight: float = 1.0):
        self.cam, self.alt, self.lattice, self.headings = cam, alt_m, lattice_m, headings
        self.min_gain, self.travel_weight = min_gain_cells, travel_weight
        self.blacklist: list[tuple[float, float]] = []

    def next_goal(self, g: G.Grid, blocked, seen: set, pos_xy, portals: dict | None = None):
        """-> ('view', x, y, heading) | ('frontier', x, y, None) | None (search complete).
        portals: door passage edges (grid.dijkstra), so goals behind a door are reachable."""
        start = g.to_cell(*pos_xy)
        b = list(blocked)
        if g.inside(*start):
            b[start[1] * g.w + start[0]] = False
        dist = G.dijkstra(g, b, start, portals)
        step = max(1, int(round(self.lattice / g.res)))
        best, bs = None, 0.0
        for k, d in dist.items():
            ix, iy = k % g.w, k // g.w
            if ix % step or iy % step:
                continue
            x, y = g.to_world(ix, iy)
            if any(math.hypot(x - bx, y - by) < 0.3 for bx, by in self.blacklist):
                continue
            for h in range(self.headings):
                hd = -math.pi + 2 * math.pi * h / self.headings
                gain = len(footprint_cells(g, self.cam, x, y, self.alt, hd, step=0.2, nrays=5) - seen)
                if gain < self.min_gain:
                    continue
                score = gain / (1.0 + self.travel_weight * d)
                if score > bs:
                    best, bs = ("view", x, y, hd), score
        if best:
            return best
        fr = frontier_cells(g)
        if not fr:
            return None
        near = set()
        for k in fr:
            ix, iy = k % g.w, k // g.w
            for dx in range(-3, 4):
                for dy in range(-3, 4):
                    near.add((iy + dy) * g.w + ix + dx)
        cands = [(d, k) for k, d in dist.items() if k in near and d > 0.3]
        cands = [(d, k) for d, k in cands
                 if not any(math.hypot(g.to_world(k % g.w, k // g.w)[0] - bx, g.to_world(k % g.w, k // g.w)[1] - by) < 0.3
                            for bx, by in self.blacklist)]
        if not cands:
            return None
        d, k = min(cands)
        x, y = g.to_world(k % g.w, k // g.w)
        return ("frontier", x, y, None)
