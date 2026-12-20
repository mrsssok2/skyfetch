"""2D occupancy grid + A* + clearance masks + ray casting (pure Python; the worlds are small: ~84 x 84 cells)."""
from __future__ import annotations

import heapq
import math

UNKNOWN, FREE, OCC = -1, 0, 100
SQRT2 = math.sqrt(2.0)


class Grid:
    def __init__(self, w: int, h: int, res: float, origin=(0.0, 0.0), fill: int = UNKNOWN):
        self.w, self.h, self.res, self.origin = w, h, res, (float(origin[0]), float(origin[1]))
        self.cells = [fill] * (w * h)

    def copy(self) -> "Grid":
        g = Grid(self.w, self.h, self.res, self.origin)
        g.cells = list(self.cells)
        return g

    def inside(self, ix: int, iy: int) -> bool:
        return 0 <= ix < self.w and 0 <= iy < self.h

    def get(self, ix: int, iy: int) -> int:
        return self.cells[iy * self.w + ix] if self.inside(ix, iy) else OCC

    def set(self, ix: int, iy: int, v: int) -> None:
        if self.inside(ix, iy):
            self.cells[iy * self.w + ix] = v

    def to_cell(self, x: float, y: float) -> tuple[int, int]:
        return (int(math.floor((x - self.origin[0]) / self.res)), int(math.floor((y - self.origin[1]) / self.res)))

    def to_world(self, ix: int, iy: int) -> tuple[float, float]:
        return (self.origin[0] + (ix + 0.5) * self.res, self.origin[1] + (iy + 0.5) * self.res)

    def count(self, v: int) -> int:
        return self.cells.count(v)


def truth_grid(res: float = 0.1) -> Grid:
    """Ground-truth occupancy of skyfetch_lab: a cell is OCC if its centre lies in a wall rectangle or outside."""
    from skyfetch_core import world_spec as W
    pad = 0.2
    n = int(round((W.SIZE + 2 * pad) / res))
    g = Grid(n, n, res, (-pad, -pad), FREE)
    rects = W.wall_rects()
    for iy in range(n):
        for ix in range(n):
            x, y = g.to_world(ix, iy)
            if not (0.0 <= x <= W.SIZE and 0.0 <= y <= W.SIZE) or any(
                    x0 <= x <= x1 and y0 <= y <= y1 for x0, x1, y0, y1 in rects):
                g.set(ix, iy, OCC)
    return g


def disk(radius_cells: float) -> list[tuple[int, int]]:
    r = int(math.floor(radius_cells))
    return [(dx, dy) for dx in range(-r, r + 1) for dy in range(-r, r + 1) if dx * dx + dy * dy <= radius_cells ** 2]


def blocked_mask(g: Grid, clearance_m: float, unknown_blocked: bool = True,
                 discs: list[tuple[float, float, float]] = ()) -> list[bool]:
    """True = not passable: within clearance of OCC, unknown (optional), or inside a disc (x, y, radius_m)."""
    blocked = [False] * (g.w * g.h)
    offs = disk(clearance_m / g.res)
    for iy in range(g.h):
        row = iy * g.w
        for ix in range(g.w):
            v = g.cells[row + ix]
            if v == OCC:
                for dx, dy in offs:
                    jx, jy = ix + dx, iy + dy
                    if 0 <= jx < g.w and 0 <= jy < g.h:
                        blocked[jy * g.w + jx] = True
            elif v == UNKNOWN and unknown_blocked:
                blocked[row + ix] = True
    for (x, y, r) in discs:
        cx, cy = g.to_cell(x, y)
        for dx, dy in disk(r / g.res):
            jx, jy = cx + dx, cy + dy
            if g.inside(jx, jy):
                blocked[jy * g.w + jx] = True
    return blocked


def _edge_disk(surface_cells: float) -> list[tuple[int, int]]:
    """Cell offsets whose SQUARE (half-size 0.5 cell) is closer than surface_cells to the centre of cell (0, 0)."""
    r = int(math.ceil(surface_cells + 0.5))
    out = []
    for dx in range(-r, r + 1):
        for dy in range(-r, r + 1):
            if math.hypot(max(abs(dx) - 0.5, 0.0), max(abs(dy) - 0.5, 0.0)) < surface_cells:
                out.append((dx, dy))
    return out


def blocked_mask_surface(g: Grid, surface_m: float, throat_clearance_m: float, narrow_m: float,
                         unknown_blocked: bool = True, discs: list[tuple[float, float, float]] = ()) -> list[bool]:
    """Like blocked_mask, but the clearance is kept from the occupied cells' EDGES (the wall surface as the map knows
    it): a cell is blocked when its centre is closer than surface_m to any occupied cell's square.
    Throats (flag surface_clearance_planning, user 2026-12-20): a cell that is passable with the old centre-based
    throat_clearance_m and has occupied cells on two OPPOSITE sides (along x or y) closer together than
    narrow_m is a door throat: it keeps the old clearance, so doors stay plannable (and are flown in the
    door-crossing mode). Open space never has occupied cells on both sides that close (rooms are 4 m)."""
    blocked = [False] * (g.w * g.h)
    offs = _edge_disk(surface_m / g.res)
    occ = [v == OCC for v in g.cells]
    for iy in range(g.h):
        row = iy * g.w
        for ix in range(g.w):
            if occ[row + ix]:
                for dx, dy in offs:
                    jx, jy = ix + dx, iy + dy
                    if 0 <= jx < g.w and 0 <= jy < g.h:
                        blocked[jy * g.w + jx] = True
    loose = blocked_mask(g, throat_clearance_m, False)
    reach = int(math.ceil(narrow_m / g.res)) + 1

    def first_occ(ix, iy, sx, sy):
        step = g.res * math.hypot(sx, sy)
        for k in range(1, reach + 1):
            jx, jy = ix + sx * k, iy + sy * k
            if not (0 <= jx < g.w and 0 <= jy < g.h):
                return math.inf
            if occ[jy * g.w + jx]:
                return (k - 0.5) * step                       # to the near edge of that cell (approximately)
        return math.inf

    strict = list(blocked)
    for k in range(g.w * g.h):
        if strict[k] and not loose[k] and not occ[k] and g.cells[k] != UNKNOWN:
            ix, iy = k % g.w, k // g.w
            for sx, sy in ((1, 0), (0, 1)):          # axis pairs only: in a room corner the two DIAGONAL rays hit
                                                     # the two walls < narrow_m apart (a false throat). A door in a
                                                     # diagonal wall is not carved: unplannable = fails safe
                if first_occ(ix, iy, sx, sy) + first_occ(ix, iy, -sx, -sy) < narrow_m:
                    blocked[k] = False
                    # the channel continues along the passage (perpendicular to the narrow pair) through cells that
                    # are passable with the old clearance, until open space (strict-free), at most narrow_m
                    px, py = sy, sx
                    for sgn in (1, -1):
                        for j in range(1, reach + 1):
                            jx, jy = ix + sgn * px * j, iy + sgn * py * j
                            if not (0 <= jx < g.w and 0 <= jy < g.h):
                                break
                            m = jy * g.w + jx
                            if not strict[m] or loose[m] or g.cells[m] == UNKNOWN:
                                break
                            blocked[m] = False
                    break
    for k, v in enumerate(g.cells):
        if v == UNKNOWN and unknown_blocked:
            blocked[k] = True
    for (x, y, r) in discs:
        cx, cy = g.to_cell(x, y)
        for dx, dy in disk(r / g.res):
            jx, jy = cx + dx, cy + dy
            if g.inside(jx, jy):
                blocked[jy * g.w + jx] = True
    return blocked


NEIGH = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2)]


def dijkstra(g: Grid, blocked: list[bool], start: tuple[int, int], portals: dict | None = None) -> dict[int, float]:
    """Path length (m) from start to every reachable cell (start may itself be blocked: we are already there).
    portals: {cell: [(cell2, cost_m), ...]} extra edges (door passage edges, skyfetch_core/door_graph.py)."""
    sx, sy = start
    if not g.inside(sx, sy):
        return {}
    dist = {sy * g.w + sx: 0.0}
    heap = [(0.0, sx, sy)]
    while heap:
        d, x, y = heapq.heappop(heap)
        if d > dist.get(y * g.w + x, math.inf):
            continue
        for dx, dy, c in NEIGH:
            nx, ny = x + dx, y + dy
            if not (0 <= nx < g.w and 0 <= ny < g.h):
                continue
            k = ny * g.w + nx
            if blocked[k]:
                continue
            if dx and dy and (blocked[y * g.w + nx] or blocked[ny * g.w + x]):
                continue                                         # no diagonal squeeze past corners
            nd = d + c * g.res
            if nd < dist.get(k, math.inf):
                dist[k] = nd
                heapq.heappush(heap, (nd, nx, ny))
        if portals:
            for k, cost in portals.get(y * g.w + x, ()):
                nd = d + cost
                if nd < dist.get(k, math.inf):
                    dist[k] = nd
                    heapq.heappush(heap, (nd, k % g.w, k // g.w))
    return dist


def astar(g: Grid, blocked: list[bool], start: tuple[int, int], goal: tuple[int, int],
          portals: dict | None = None) -> list[tuple[int, int]] | None:
    """Cell path or None. portals as in dijkstra; their cost must be >= the octile distance (admissible h)."""
    if not g.inside(*goal) or blocked[goal[1] * g.w + goal[0]]:
        return None
    def h(x, y):
        dx, dy = abs(x - goal[0]), abs(y - goal[1])
        return (max(dx, dy) + (SQRT2 - 1) * min(dx, dy)) * g.res
    sk = start[1] * g.w + start[0]
    came, cost = {sk: None}, {sk: 0.0}
    heap = [(h(*start), 0.0, start)]
    while heap:
        _, d, (x, y) = heapq.heappop(heap)
        if (x, y) == goal:
            path, k = [], goal[1] * g.w + goal[0]
            while k is not None:
                path.append((k % g.w, k // g.w))
                k = came[k]
            return path[::-1]
        if d > cost.get(y * g.w + x, math.inf):
            continue
        for dx, dy, c in NEIGH:
            nx, ny = x + dx, y + dy
            if not (0 <= nx < g.w and 0 <= ny < g.h):
                continue
            k = ny * g.w + nx
            if blocked[k] or (dx and dy and (blocked[y * g.w + nx] or blocked[ny * g.w + x])):
                continue
            nd = d + c * g.res
            if nd < cost.get(k, math.inf):
                cost[k], came[k] = nd, y * g.w + x
                heapq.heappush(heap, (nd + h(nx, ny), nd, (nx, ny)))
        if portals:
            for k, pc in portals.get(y * g.w + x, ()):
                nd = d + pc
                if nd < cost.get(k, math.inf):
                    cost[k], came[k] = nd, y * g.w + x
                    px, py = k % g.w, k // g.w
                    heapq.heappush(heap, (nd + h(px, py), nd, (px, py)))
    return None


def line_clear(g: Grid, blocked: list[bool], a: tuple[float, float], b: tuple[float, float]) -> bool:
    n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (g.res * 0.5)))
    for i in range(n + 1):
        x = a[0] + (b[0] - a[0]) * i / n
        y = a[1] + (b[1] - a[1]) * i / n
        ix, iy = g.to_cell(x, y)
        if not g.inside(ix, iy) or blocked[iy * g.w + ix]:
            return False
    return True


def smooth(g: Grid, blocked: list[bool], cells: list[tuple[int, int]], start_xy=None) -> list[tuple[float, float]]:
    """Cell path -> few waypoints (greedy line of sight on the passable mask)."""
    pts = [g.to_world(*c) for c in cells]
    if start_xy is not None:
        pts[0] = start_xy
    out, i = [pts[0]], 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not line_clear(g, blocked, pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def raycast(g: Grid, x: float, y: float, ang: float, rng: float, step: float | None = None):
    """Yield (ix, iy, value) along a ray until the first OCC cell (inclusive) or the range."""
    step = step or g.res * 0.5
    c, s = math.cos(ang), math.sin(ang)
    last = None
    for i in range(1, int(rng / step) + 1):
        ix, iy = g.to_cell(x + c * step * i, y + s * step * i)
        if (ix, iy) == last:
            continue
        last = (ix, iy)
        v = g.get(ix, iy)
        yield ix, iy, v
        if v == OCC:
            return
