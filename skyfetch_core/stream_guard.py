"""Keeps PX4's offboard stream alive while the control thread is busy (INC-2026-12-21-04; INC-2026-12-21-03).

mission_node runs everything in one executor thread: SLAM maps, planning (S3 run 8: every setpoint gap > 0.3 s, max
0.608 s, started at an EXPLORE_PLAN tick) and the detector. PX4 leaves offboard and LANDs after COM_OF_LOSS_T = 1.0 s
without setpoints. StreamGuard wraps the PX4 interface given to Flight: it forwards every call, remembers the last
control cycle (the heartbeat and, if that cycle had one, the trajectory setpoint) and a small thread re-sends exactly
that cycle every `period` while the control thread has been silent for more than `stale`.

Safety: it only REPEATS position setpoints (holding the carrot); a VELOCITY is never repeated: a cycle that carried one
is repeated with zero velocity (with its position if it had one, else a pure zero-velocity hold; user 2026-12-21); a landing cycle
(heartbeat only, INC-2026-12-20-09) stays heartbeat only; and after `max_hold` s of silence it stops, so a real hang of
the control thread still reaches PX4's offboard-loss failsafe (LAND) about max_hold + COM_OF_LOSS_T later.
"""
from __future__ import annotations

import threading
import time


class StreamGuard:
    def __init__(self, px4, period: float = 0.05, stale: float = 0.1, max_hold: float = 1.5, start: bool = True):
        self._px4 = px4
        self.period, self.stale, self.max_hold = period, stale, max_hold
        self._lock = threading.RLock()
        self._hb_t = None
        self._sp = None                   # kwargs of the setpoint of the last cycle, or None
        self._last_main = None            # monotonic time of the last call from the control thread
        self.resends = 0
        self.max_main_gap = 0.0           # longest control-thread silence seen (s)
        self._run = True
        self._th = None
        if start:
            self._th = threading.Thread(target=self._loop, daemon=True)
            self._th.start()

    # ---- forwarded calls from the control thread
    def offboard_control_mode(self, t):
        with self._lock:
            now = time.monotonic()
            if self._last_main is not None:
                self.max_main_gap = max(self.max_main_gap, now - self._last_main)
            self._last_main = now
            self._hb_t, self._sp = t, None            # a new control cycle starts with its heartbeat
            return self._px4.offboard_control_mode(t)

    def trajectory_setpoint(self, t, **kw):
        with self._lock:
            self._last_main = time.monotonic()
            rep = dict(kw)
            if rep.get("velocity") is not None:            # never repeat a (stale) velocity: hold instead
                rep["velocity"] = (0.0, 0.0, 0.0)
            self._sp = (t, rep)
            return self._px4.trajectory_setpoint(t, **kw)

    def __getattr__(self, name):
        return getattr(self._px4, name)

    def stop(self):
        self._run = False
        if self._th is not None:
            self._th.join(timeout=2)

    # ---- the guard thread
    def _loop(self):
        while self._run:
            time.sleep(self.period)
            with self._lock:
                if self._last_main is None:
                    continue
                silent = time.monotonic() - self._last_main
                if silent <= self.stale or silent > self.max_hold:
                    continue
                self._px4.offboard_control_mode(self._hb_t)
                if self._sp is not None:
                    t, kw = self._sp
                    self._px4.trajectory_setpoint(t, **kw)
                self.resends += 1
