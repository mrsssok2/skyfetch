"""Carry-walk command loop (fix of INC-2026-12-21-07, design.md §12.19). The d1 rerun's loop published /cmd_vel only
after two blocking `gz model -p` queries (~0.75 s sim per cycle), longer than the policy node's 0.5 s cmd_timeout, so
the policy fell back to the stand pose every cycle. Here poses come in asynchronously (on_pose, e.g. from the
ground-truth odometry topic) and the command is re-computed and re-published on a fast sim-time timer (tick).
A pose older than pose_max_age_s gives a zero command: never walk blind."""
from __future__ import annotations

from skyfetch_core.walk_follow import Follower

CARRY_MAX_MPS = 0.08          # safety.yaml payload.ugv_carry_max_mps (unchanged); checked by Follower


class CarryWalker:
    def __init__(self, pts, speed: float, yaw_hold: float, period_s: float = 0.05, pose_max_age_s: float = 0.3,
                 door: dict | None = None):
        d = dict(door or {})
        k_ct = d.pop("k_ct", 0.0)
        self.f = Follower(pts, speed, yaw_hold, speed_max=CARRY_MAX_MPS, k_ct=k_ct, door=d or None)
        self.period_s, self.pose_max_age_s = period_s, pose_max_age_s
        self.pose, self.pose_t = None, None
        self.stale_ticks, self.ticks = 0, 0
        self.last_cmd = (0.0, 0.0, 0.0)
        self.aborted, self.abort_t = False, None     # INC-2026-12-21-09: stop at once when the fingers close

    @property
    def done(self) -> bool:
        return self.f.done or self.aborted

    def on_fingers(self, t: float, held: bool) -> None:
        if not held and not self.aborted:
            self.aborted, self.abort_t = True, t

    def on_pose(self, t: float, x: float, y: float, yaw: float) -> None:
        self.pose, self.pose_t = (x, y, yaw), t

    def tick(self, now: float):
        self.ticks += 1
        if self.aborted:
            self.last_cmd = (0.0, 0.0, 0.0)
        elif self.pose is None or now - self.pose_t > self.pose_max_age_s:
            self.stale_ticks += 1
            self.last_cmd = (0.0, 0.0, 0.0)
        else:
            self.last_cmd = self.f.cmd(*self.pose, now)
        return self.last_cmd
