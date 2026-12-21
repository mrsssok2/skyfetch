"""S5c carry walk (design.md §12.19): path follower for the gurdy2 walking policy (omnidirectional /cmd_vel: vx, vy in
the base frame, wz). The heading is held (the object hangs behind the body in the arm's grasp zone); the robot walks
sideways / forwards along the path at a constant commanded speed, never above the carry limit."""
from __future__ import annotations

import math


class Follower:
    def __init__(self, pts, speed: float, yaw_hold: float, tol: float = 0.03, advance: float = 0.06,
                 k_yaw: float = 1.0, wz_max: float = 0.3, speed_max: float | None = None):
        if speed_max is not None and speed > speed_max + 1e-12:
            raise ValueError(f"carry speed {speed} above the limit {speed_max}")
        self.pts, self.i = [tuple(p) for p in pts], 1
        self.speed, self.yaw_hold, self.tol, self.adv = speed, yaw_hold, tol, advance
        self.k_yaw, self.wz_max = k_yaw, wz_max
        self.done = False

    def cmd(self, x: float, y: float, yaw: float):
        """-> (vx, vy, wz) in the base frame; (0, 0, 0) once at the last point (within tol)."""
        while self.i < len(self.pts) - 1 and math.hypot(self.pts[self.i][0] - x, self.pts[self.i][1] - y) < self.adv:
            self.i += 1
        tx, ty = self.pts[self.i]
        dx, dy = tx - x, ty - y
        d = math.hypot(dx, dy)
        if self.i == len(self.pts) - 1 and d < self.tol:
            self.done = True
            return 0.0, 0.0, 0.0
        ux, uy = dx / d * self.speed, dy / d * self.speed            # world frame, constant speed
        c, s = math.cos(yaw), math.sin(yaw)
        vx, vy = c * ux + s * uy, -s * ux + c * uy
        e = (self.yaw_hold - yaw + math.pi) % (2 * math.pi) - math.pi
        wz = max(-self.wz_max, min(self.wz_max, self.k_yaw * e))
        return vx, vy, wz
