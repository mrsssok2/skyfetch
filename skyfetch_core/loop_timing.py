"""Control-loop timing record (IMU-gap diagnostic, user 2026-12-22). Report only: no behaviour depends on it.
  tick(sim_t, wall_dur, state, what): one control tick; `what` = wall seconds per part (mission tick, mapping, ...)
  infer(sim_t0, wall_dur): one detector inference (worker thread)
  clock(wall, sim): sim/wall pairs; a wall interval >= stall_s with sim advancing < 25 % of it = a gz stall"""
from __future__ import annotations


class LoopTiming:
    def __init__(self, slow_s: float = 0.03, stall_s: float = 0.2, keep: int = 2000):
        self.slow_s, self.stall_s, self.keep = slow_s, stall_s, keep
        self.n, self.durs, self.slow, self.inf, self.stalls = 0, [], [], [], []
        self.late = []                    # tick START gaps >= slow_s + period (other callbacks / GIL held elsewhere)
        self._last_clock = None

    def tick(self, sim_t: float, wall_dur: float, state: str, what: dict | None = None,
             start_gap: float | None = None, period: float = 0.05) -> None:
        self.n += 1
        if start_gap is not None and start_gap >= period + self.slow_s and len(self.late) < self.keep:
            self.late.append({"t": round(sim_t, 3), "start_gap_s": round(start_gap, 4), "state": state})
        self.durs.append(wall_dur)
        if wall_dur >= self.slow_s and len(self.slow) < self.keep:
            self.slow.append({"t": round(sim_t, 3), "wall_s": round(wall_dur, 4), "state": state,
                              "what": {k: round(v, 4) for k, v in (what or {}).items()}})

    def infer(self, sim_t0: float, wall_dur: float) -> None:
        if len(self.inf) < 20000:
            self.inf.append((round(sim_t0, 3), round(wall_dur, 4)))

    def clock(self, wall: float, sim: float) -> None:
        if self._last_clock is not None:
            w0, s0 = self._last_clock
            dw, ds = wall - w0, sim - s0
            if dw >= self.stall_s and ds < 0.25 * dw and len(self.stalls) < self.keep:
                self.stalls.append({"t": round(s0, 3), "wall_gap_s": round(dw, 3), "sim_adv_s": round(ds, 3)})
        self._last_clock = (wall, sim)

    def summary(self) -> dict:
        d = sorted(self.durs)
        q = (lambda p: round(d[min(len(d) - 1, int(p * len(d)))], 4)) if d else (lambda p: None)
        iw = sorted(w for _, w in self.inf)
        return {"ticks": self.n, "slow_ticks": len(self.slow), "slow_s": self.slow_s, "late_starts": self.late,
                "wall_s": {"median": q(0.5), "p95": q(0.95), "p99": q(0.99), "max": round(d[-1], 4) if d else None},
                "slow": self.slow, "sim_stalls": self.stalls,
                "infer": {"n": len(self.inf), "median_s": iw[len(iw) // 2] if iw else None,
                          "max_s": iw[-1] if iw else None, "list": self.inf}}
