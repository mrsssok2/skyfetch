"""Carry-walk command loop (fix of INC-2026-12-21-07, design.md §12.19). The d1 rerun's loop published /cmd_vel only
after two blocking `gz model -p` queries (~0.75 s sim per cycle), longer than the policy node's 0.5 s cmd_timeout, so
the policy fell back to the stand pose every cycle. Here poses come in asynchronously (on_pose, e.g. from the
ground-truth odometry topic) and the command is re-computed and re-published on a fast sim-time timer (tick).
A pose older than pose_max_age_s gives a zero command: never walk blind.
guard (flag ugv_lidar_stop_guard; safety.yaml ugv_lidar_guard): every command is checked against the latest own-lidar
scan (on_scan); obstacle ahead -> stop for good (aborted, abort_why "lidar ..."); no scan / scan older than
scan_max_age_s -> zero command."""
from __future__ import annotations

import math

from skyfetch_core.walk_follow import Follower

CARRY_MAX_MPS = 0.08          # safety.yaml payload.ugv_carry_max_mps (unchanged); checked by Follower


class CarryWalker:
    def __init__(self, pts, speed: float, yaw_hold: float, period_s: float = 0.05, pose_max_age_s: float = 0.3,
                 door: dict | None = None, guard: dict | None = None):
        d = dict(door or {})
        k_ct = d.pop("k_ct", 0.0)
        sm = {k: d.pop(k) for k in ("smooth_tau", "accel") if k in d}   # flag carry_cmd_smoothing
        self.f = Follower(pts, speed, yaw_hold, speed_max=CARRY_MAX_MPS, k_ct=k_ct, door=d or None, **sm)
        self.period_s, self.pose_max_age_s = period_s, pose_max_age_s
        self.pose, self.pose_t = None, None
        self.stale_ticks, self.ticks = 0, 0
        self.last_cmd = (0.0, 0.0, 0.0)
        self.aborted, self.abort_t = False, None     # INC-2026-12-21-09: stop at once when the fingers close
        self.abort_why = ""
        self.guard, self.scan, self.scan_t = guard, None, None
        self.guard_stop = None                       # the guard's check at the stop (report)
        self.no_scan_ticks = 0

    @property
    def done(self) -> bool:
        return self.f.done or self.aborted

    def on_fingers(self, t: float, held: bool) -> None:
        if not held and not self.aborted:
            self.aborted, self.abort_t, self.abort_why = True, t, "fingers closed"

    def on_scan(self, t: float, angles_body, ranges) -> None:
        self.scan, self.scan_t = (list(angles_body), list(ranges)), t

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
            cmd = self.f.cmd(*self.pose, now)
            if self.guard is not None and (cmd[0] or cmd[1]):
                if self.scan is None or now - self.scan_t > self.guard["scan_max_age_s"]:
                    self.no_scan_ticks += 1
                    cmd = (0.0, 0.0, 0.0)
                else:
                    from skyfetch_core.lidar_guard import check
                    x, y, yaw = self.pose
                    c, s_ = math.cos(yaw), math.sin(yaw)
                    tw = (c * cmd[0] - s_ * cmd[1], s_ * cmd[0] + c * cmd[1])
                    g = check(x, y, yaw, tw, *self.scan, self.guard)
                    if g["stop"]:
                        self.aborted, self.abort_t = True, now
                        self.abort_why = f"lidar: obstacle {g['nearest_ahead_m']} m ahead ({g['n_ahead']} beams)"
                        self.guard_stop = dict(g, xy=[round(x, 3), round(y, 3)])
                        cmd = (0.0, 0.0, 0.0)
            self.last_cmd = cmd
        return self.last_cmd
