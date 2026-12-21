"""Offboard stream as SENT by our node, at full rate (user 2026-12-21: no PX4 logging change). PX4's logger keeps
trajectory_setpoint at most every 200 ms and offboard_control_mode every 100 ms, so the ulog-based gap could not see
gaps < 0.2 s. Every publish (control thread and StreamGuard thread) is recorded with the node's sim time, and PX4's
nav_state changes from vehicle_status, so gaps are reported only while PX4 is in OFFBOARD (14)."""
from __future__ import annotations

import bisect
import threading
import time

NAV_OFFBOARD = 14


class StreamLog:
    def __init__(self):
        self.t: dict[str, list] = {}
        self.w: dict[str, list] = {}             # wall time (time.monotonic) of the same sends
        self.navs: list = []                     # (t, nav_state) changes
        self.navs_w: list = []                   # (wall, nav_state) changes
        self._lock = threading.Lock()

    def record(self, kind: str, t: float, wall: float | None = None) -> None:
        w = time.monotonic() if wall is None else wall
        with self._lock:
            self.t.setdefault(kind, []).append(t)
            self.w.setdefault(kind, []).append(w)

    def nav(self, t: float, state: int, wall: float | None = None) -> None:
        w = time.monotonic() if wall is None else wall
        with self._lock:
            if not self.navs or self.navs[-1][1] != state:
                self.navs.append((t, int(state)))
                self.navs_w.append((w, int(state)))

    @staticmethod
    def _in(navs, t: float) -> bool:
        i = bisect.bisect_right([x[0] for x in navs], t) - 1
        return i >= 0 and navs[i][1] == NAV_OFFBOARD

    def _in_offboard(self, t: float) -> bool:
        return self._in(self.navs, t)

    def summary(self) -> dict:
        with self._lock:
            raw = {k: list(v) for k, v in self.t.items()}
            data = {k: sorted(v) for k, v in self.t.items()}
            wall = {k: sorted(v) for k, v in self.w.items()}
            navs, navs_w = list(self.navs), list(self.navs_w)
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
            ws = wall.get(k, [])
            gw = [(b - a, a) for a, b in zip(ws, ws[1:]) if self._in(navs_w, a) and self._in(navs_w, b)]
            mw, atw = max(gw) if gw else (None, None)
            out[k]["wall"] = {"max_gap_s": None if mw is None else round(mw, 4),
                              "at_wall_s": None if atw is None else round(atw - (ws[0] if ws else 0.0), 3),
                              "gaps_over_0.2": sum(1 for d, _ in gw if d > 0.2),
                              "gaps_over_0.3": sum(1 for d, _ in gw if d > 0.3)}
            out[k]["sim_clock_frozen_sends"] = sum(1 for a, b in zip(raw[k], raw[k][1:]) if b == a)
        out["nav_states"] = [[round(t, 3), s] for t, s in navs]
        return out
