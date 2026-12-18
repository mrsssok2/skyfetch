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


NEIGH = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2)]


def dijkstra(g: Grid, blocked: list[bool], start: tuple[int, int]) -> dict[int, float]:
    """Path length (m) from start to every reachable cell (start may itself be blocked: we are already there)."""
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
    return dist


def astar(g: Grid, blocked: list[bool], start: tuple[int, int], goal: tuple[int, int]) -> list[tuple[int, int]] | None:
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
