"""Progress watchdog for the hexapod program (reliability pass, user 2026-12-22): a hang becomes a reported failure.
Trips when the sim clock has not advanced for sim_stall_s (wall), when no progress was noted for stall_s (wall), or
when the wall budget is used up. check() -> reason string or None."""
from __future__ import annotations


class ProgressWatchdog:
    def __init__(self, stall_s: float = 900.0, sim_stall_s: float = 120.0, budget_s: float = 2700.0,
                 wall0: float = 0.0):
        self.stall_s, self.sim_stall_s, self.budget_s, self.wall0 = stall_s, sim_stall_s, budget_s, wall0
        self.last_note, self.last_what = wall0, "start"
        self.last_sim, self.last_sim_wall = None, wall0

    def note(self, what: str, wall: float) -> None:
        self.last_note, self.last_what = wall, what

    def clock(self, sim: float, wall: float) -> None:
        if self.last_sim is None or sim > self.last_sim + 1e-6:
            self.last_sim, self.last_sim_wall = sim, wall

    def check(self, wall: float) -> str | None:
        if wall - self.last_sim_wall >= self.sim_stall_s:
            return f"sim clock not advancing for {wall - self.last_sim_wall:.0f} s (last progress: {self.last_what})"
        if wall - self.last_note >= self.stall_s:
            return f"no progress for {wall - self.last_note:.0f} s after {self.last_what}"
        if wall - self.wall0 >= self.budget_s:
            return f"wall budget {self.budget_s:.0f} s used up (last progress: {self.last_what})"
        return None
