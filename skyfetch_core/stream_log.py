"""Offboard stream as SENT by our node, at full rate (user 2026-12-21: no PX4 logging change). PX4's logger keeps
trajectory_setpoint at most every 200 ms and offboard_control_mode every 100 ms, so the ulog-based gap could not see
gaps < 0.2 s. Every publish (control thread and StreamGuard thread) is recorded with the node's sim time, and PX4's
nav_state changes from vehicle_status, so gaps are reported only while PX4 is in OFFBOARD (14)."""
from __future__ import annotations

import bisect
import threading

NAV_OFFBOARD = 14


class StreamLog:
    def __init__(self):
        self.t: dict[str, list] = {}
        self.navs: list = []                     # (t, nav_state) changes
        self._lock = threading.Lock()

    def record(self, kind: str, t: float) -> None:
        with self._lock:
            self.t.setdefault(kind, []).append(t)

    def nav(self, t: float, state: int) -> None:
        with self._lock:
            if not self.navs or self.navs[-1][1] != state:
                self.navs.append((t, int(state)))

    def _in_offboard(self, t: float) -> bool:
        i = bisect.bisect_right([x[0] for x in self.navs], t) - 1
        return i >= 0 and self.navs[i][1] == NAV_OFFBOARD

    def summary(self) -> dict:
        with self._lock:
            data = {k: sorted(v) for k, v in self.t.items()}
            navs = list(self.navs)
        self.navs = navs
        out = {}
        for k, ts in data.items():
            g = [(b - a, a) for a, b in zip(ts, ts[1:])]
            go = [(d, a) for d, a in g if self._in_offboard(a) and self._in_offboard(a + d)]
            mx, at = max(g) if g else (None, None)
            mo, ato = max(go) if go else (None, None)
            out[k] = {"n": len(ts), "max_gap_s": None if mx is None else round(mx, 4),
                      "max_gap_at_s": None if at is None else round(at, 3),
                      "in_offboard": {"max_gap_s": None if mo is None else round(mo, 4),
                                      "at_s": None if ato is None else round(ato, 3),
                                      "gaps_over_0.2": sum(1 for d, _ in go if d > 0.2),
                                      "gaps_over_0.3": sum(1 for d, _ in go if d > 0.3)}}
        out["nav_states"] = [[round(t, 3), s] for t, s in navs]
        return out
