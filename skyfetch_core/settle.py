"""Put-down settle (flag put_down_settle; S7 m01 run 2: the can swung 0.57 rad in the grip when the walk ended, was put
down tilted and tipped onto its side). STATUS 2026-12-23: the signal below is SHOWN NOT TO WORK in Gazebo (dev kick
runs: the can fills the whole ROI -> centroid fixed, "settled" while the true tilt was 0.07-0.12 rad; the extinguisher's
0.17 -> 0.05 rad was not seen either). Kept for the record; NOT forced on anywhere. No incident until a working fix.

The robot's own signal: in the carry pose the held object fills the centre of the wrist depth image with pixels that
have no depth (too close: held_check BLANK). The camera is rigid with the gripper, so when the object swings in the
grip that blank region moves in the image. Reference = its centroid just after the lift (object at rest); settled =
the centroid is within `offset_px` of the reference AND moves less than `motion_px` over `window_s`."""
from __future__ import annotations

import math

import numpy as np

ROI_HALF = 80                   # px: centre 160 x 160 of the 320 x 240 wrist image (the held object + margin)


def blank_centroid(depth, roi_half: int = ROI_HALF):
    """(cx, cy, frac) of the no-depth pixels in the centre ROI (image px); None if there is no blank region."""
    d = np.asarray(depth, float)
    h, w = d.shape[:2]
    y0, y1 = max(0, h // 2 - roi_half), min(h, h // 2 + roi_half)
    x0, x1 = max(0, w // 2 - roi_half), min(w, w // 2 + roi_half)
    r = d[y0:y1, x0:x1]
    m = ~np.isfinite(r) | (r <= 0.0)
    n = int(m.sum())
    if n < 50:
        return None
    ys, xs = np.nonzero(m)
    return (float(xs.mean() + x0), float(ys.mean() + y0), n / m.size)


class SwingMeter:
    def __init__(self, ref, offset_px: float, motion_px: float, window_s: float):
        self.ref, self.off, self.mot, self.win = ref, offset_px, motion_px, window_s
        self.rows: list = []                     # (t, cx, cy)

    def add(self, t: float, c) -> None:
        if c is not None:
            self.rows.append((t, c[0], c[1]))

    def offset(self) -> float | None:
        if not self.rows or self.ref is None:
            return None
        return math.hypot(self.rows[-1][1] - self.ref[0], self.rows[-1][2] - self.ref[1])

    def motion(self) -> float | None:
        """Largest centroid spread (px) over the last window_s; None until the window is covered."""
        if not self.rows or self.rows[-1][0] - self.rows[0][0] < self.win:
            return None
        t1 = self.rows[-1][0]
        w = [(x, y) for t, x, y in self.rows if t >= t1 - self.win]
        xs, ys = [p[0] for p in w], [p[1] for p in w]
        return math.hypot(max(xs) - min(xs), max(ys) - min(ys))

    def settled(self) -> bool:
        m, o = self.motion(), self.offset()
        return m is not None and m <= self.mot and (o is None or o <= self.off)
