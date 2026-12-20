"""Diagnostic recording for the SLAM map (explore run 4: map corrupted, cause not saved; user 2026-12-20).

SlamDiag keeps, in sim time:
  - the map -> uav/odom transform that slam_toolbox publishes (x, y, yaw) every period_s (with GT odometry it should
    stay at identity; any shift is applied to every scan SLAM inserts afterwards),
  - a copy of the map every map_every_s, with the drone's GT pose, so a corruption can be dated.
Host-only: no behaviour change, the mission never reads it.
"""
from __future__ import annotations

import math


def quat_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class SlamDiag:
    def __init__(self, period_s: float = 0.5, map_every_s: float = 10.0):
        self.period_s, self.map_every_s = period_s, map_every_s
        self.tf: list = []            # (t, x, y, yaw_deg) or (t, None, why) when the lookup fails
        self.maps: list = []          # {"t", "gt", "w", "h", "res", "origin", "cells"}
        self._t_tf = -math.inf
        self._t_map = -math.inf

    def want_tf(self, t: float) -> bool:
        return t - self._t_tf >= self.period_s - 1e-9

    def add_tf(self, t: float, xyzw_trans=None, why: str = "") -> None:
        self._t_tf = t
        if xyzw_trans is None:
            self.tf.append((round(t, 2), None, why[:80]))
            return
        (tx, ty), (qx, qy, qz, qw) = xyzw_trans
        self.tf.append((round(t, 2), round(tx, 4), round(ty, 4), round(math.degrees(quat_yaw(qx, qy, qz, qw)), 3)))

    def want_map(self, t: float) -> bool:
        return t - self._t_map >= self.map_every_s - 1e-9

    def add_map(self, t: float, g, gt=None) -> None:
        self._t_map = t
        self.maps.append({"t": round(t, 2), "gt": None if gt is None else [round(v, 3) for v in gt],
                          "w": g.w, "h": g.h, "res": g.res, "origin": list(g.origin), "cells": list(g.cells)})

    def summary(self) -> dict:
        ok = [r for r in self.tf if r[1] is not None]
        if not ok:
            return {"tf_samples": 0, "tf_failed": len(self.tf)}
        shift = [math.hypot(r[1], r[2]) for r in ok]
        yaw = [abs(r[3]) for r in ok]
        i = max(range(len(ok)), key=lambda k: shift[k])
        j = max(range(len(ok)), key=lambda k: yaw[k])
        first = next((r for r, s, a in zip(ok, shift, yaw) if s > 0.05 or a > 1.0), None)
        return {"tf_samples": len(ok), "tf_failed": len(self.tf) - len(ok),
                "max_shift_m": round(shift[i], 4), "max_shift_at": ok[i],
                "max_yaw_deg": round(yaw[j], 3), "max_yaw_at": ok[j],
                "first_over_0.05m_or_1deg": first, "maps_saved": len(self.maps)}
