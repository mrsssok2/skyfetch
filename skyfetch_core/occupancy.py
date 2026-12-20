"""ROS OccupancyGrid (e.g. slam_toolbox /uav/map, any resolution / origin, no rotation) -> skyfetch Grid (0.1 m).

A target cell is OCC if any source cell inside it is occupied (>= occ_thresh), else FREE if any source cell is free
(0 <= v < occ_thresh), else UNKNOWN. Pure Python (no numpy), so the mission node and the host tests share it.
"""
from __future__ import annotations

import math

from skyfetch_core import grid as G


def fill_grid(target: G.Grid, data, width: int, height: int, res: float, origin_xy, occ_thresh: int = 65) -> G.Grid:
    occ = [False] * (target.w * target.h)
    free = [False] * (target.w * target.h)
    ox, oy = origin_xy
    for j in range(height):
        row = j * width
        cy = oy + (j + 0.5) * res
        ty = int(math.floor((cy - target.origin[1]) / target.res))
        if not 0 <= ty < target.h:
            continue
        for i in range(width):
            v = data[row + i]
            if v < 0:
                continue
            tx = int(math.floor((ox + (i + 0.5) * res - target.origin[0]) / target.res))
            if not 0 <= tx < target.w:
                continue
            k = ty * target.w + tx
            if v >= occ_thresh:
                occ[k] = True
            else:
                free[k] = True
    target.cells = [G.OCC if o else (G.FREE if f else G.UNKNOWN) for o, f in zip(occ, free)]
    return target


def coverage(truth: G.Grid, known: G.Grid) -> dict:
    """Map coverage vs the truth grid, inner area only: share of truth-FREE cells known FREE, of truth-OCC wall cells
    known OCC, and the number of truth-FREE cells mapped as OCC (false walls)."""
    tf = kf = to = ko = false_occ = 0
    for t, k in zip(truth.cells, known.cells):
        if t == G.FREE:
            tf += 1
            kf += k == G.FREE
            false_occ += k == G.OCC
        elif t == G.OCC:
            to += 1
            ko += k == G.OCC
    return {"free_known_pct": round(100 * kf / tf, 1) if tf else None,
            "walls_known_pct": round(100 * ko / to, 1) if to else None,
            "false_occ_cells": false_occ, "truth_free_cells": tf}
