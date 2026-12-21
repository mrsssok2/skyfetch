"""S5c carry walk (design.md §12.19): path follower for the gurdy2 walking policy (omnidirectional /cmd_vel: vx, vy in
the base frame, wz). The heading is held (the object hangs behind the body in the arm's grasp zone); the robot walks
sideways / forwards along the path at a constant commanded speed, never above the carry limit.

Flag ugv_door_crossing (user 2026-12-21, after the d2 near-miss: 6 mm from the A-B jamb, 16 cm off the door centre):
  * k_ct > 0: cross-track correction: the direction is the segment direction plus k_ct * (offset back to the line),
    normalised, so the speed stays the commanded one;
  * door: waypoints tagged "approach" (ugv_doors.door_route) are stop points: arrive within arrive_tol, stand
    settle_s, then measure the offset from the door line (approach -> exit); cross only if <= align_tol, else walk
    back to the point and try again; not aligned within max_s -> abort ("not aligned"): never cross unaligned.
Waypoints are (x, y) or (x, y, tag)."""
from __future__ import annotations

import math


def _xy(p):
    return float(p[0]), float(p[1])


def _tag(p):
    return p[2] if len(p) > 2 else None


class Follower:
    def __init__(self, pts, speed: float, yaw_hold: float, tol: float = 0.03, advance: float = 0.06,
                 k_yaw: float = 1.0, wz_max: float = 0.3, speed_max: float | None = None,
                 k_ct: float = 0.0, door: dict | None = None):
        if speed_max is not None and speed > speed_max + 1e-12:
            raise ValueError(f"carry speed {speed} above the limit {speed_max}")
        self.raw = [tuple(p) for p in pts]
        self.pts, self.i = [_xy(p) for p in pts], 1
        self.tags = [_tag(p) for p in pts]
        self.speed, self.yaw_hold, self.tol, self.adv = speed, yaw_hold, tol, advance
        self.k_yaw, self.wz_max, self.k_ct = k_yaw, wz_max, k_ct
        self.door = door
        self.done, self.aborted, self.abort_why = False, False, ""
        self.state, self.t_state = "go", None
        self.doors: list[dict] = []                    # per door: offset_m at the check, aligned, tries, t
        self._dt0 = None                               # time of the first arrival at the current approach point

    def _abort(self, why):
        self.aborted, self.abort_why, self.done = True, why, True
        return 0.0, 0.0, 0.0

    def _stop_point(self, i) -> bool:
        return i == len(self.pts) - 1 or (self.door is not None and self.tags[i] == "approach")

    def _door_line(self):
        """approach -> exit line for the approach point at self.i (exit = the next 'exit' tag)."""
        a = self.pts[self.i]
        for j in range(self.i + 1, len(self.pts)):
            if self.tags[j] == "exit":
                return a, self.pts[j]
        return a, self.pts[min(self.i + 1, len(self.pts) - 1)]

    def cmd(self, x: float, y: float, yaw: float, now: float | None = None):
        """-> (vx, vy, wz) in the base frame; (0, 0, 0) once at the last point (within tol), while standing at a door
        approach point, and after an abort."""
        if self.done:
            return 0.0, 0.0, 0.0
        if self.state == "settle":
            if now - self.t_state < self.door["settle_s"]:
                return 0.0, 0.0, 0.0
            rec = self.doors[-1]
            if self.door.get("measure") is not None and not self._measure(x, y, yaw, rec):
                if rec["measure_fails"] >= 2:
                    return self._abort(f"door not measured: {rec['measure_why']} (twice)")
                self.t_state = now                          # stand again, re-measure once
                return 0.0, 0.0, 0.0
            a, e = self._door_line()
            off = _offset((x, y), a, e)
            rec["tries"] += 1
            rec["offset_m"] = round(off, 4)
            if off <= self.door["align_tol"]:
                rec["aligned"], rec["t"] = True, now
                self.state, self.i = "go", self.i + 1
            elif now - self._dt0 > self.door["max_s"]:
                return self._abort(f"door not aligned: offset {off:.3f} m > {self.door['align_tol']} m after "
                                   f"{rec['tries']} tries")
            else:
                self.state = "realign"                      # walk back to the approach point, check again
        while not self._stop_point(self.i) and self._passed(x, y):
            self.i += 1
        tx, ty = self.pts[self.i]
        d = math.hypot(tx - x, ty - y)
        stop = self._stop_point(self.i)
        is_app = self.door is not None and self.tags[self.i] == "approach"
        arrive = self.door["arrive_tol"] if is_app else self.tol
        if stop and (d < arrive or (self.state == "realign" and d < arrive)):
            if is_app:
                if self.state == "go":
                    jd = next((k for k in range(self.i + 1, len(self.pts)) if self.tags[k] == "door"), None)
                    mc = self.pts[jd] if jd is not None else (tx, ty)
                    self.doors.append({"approach": [round(tx, 3), round(ty, 3)], "tries": 0, "aligned": False,
                                       "offset_m": None, "t": None, "map_centre": [round(mc[0], 3), round(mc[1], 3)],
                                       "source": "map", "measured_centre": None, "measure_fails": 0,
                                       "measure_why": ""})
                    self._dt0 = now
                self.state, self.t_state = "settle", now
                return 0.0, 0.0, 0.0
            self.done = True
            return 0.0, 0.0, 0.0
        if is_app and self.state == "realign" and now - self._dt0 > self.door["max_s"]:
            return self._abort("door not aligned: could not get back to the approach point in time")
        ux, uy = (tx - x) / d, (ty - y) / d                  # pure pursuit (old behaviour)
        if self.k_ct > 0 and self.i > 0 and self.state == "go":
            ax, ay = self.pts[self.i - 1]
            sx, sy = tx - ax, ty - ay
            L = math.hypot(sx, sy)
            if L > 1e-6:
                sx, sy = sx / L, sy / L
                e = (x - ax) * -sy + (y - ay) * sx           # signed offset to the left of the segment
                if d > self.adv:                             # near the point: aim at it directly
                    ux, uy = sx - self.k_ct * e * -sy, sy - self.k_ct * e * sx
                    n = math.hypot(ux, uy)
                    ux, uy = ux / n, uy / n
        ux, uy = ux * self.speed, uy * self.speed            # world frame, constant speed
        c, s = math.cos(yaw), math.sin(yaw)
        vx, vy = c * ux + s * uy, -s * ux + c * uy
        er = (self.yaw_hold - yaw + math.pi) % (2 * math.pi) - math.pi
        wz = max(-self.wz_max, min(self.wz_max, self.k_yaw * er))
        return vx, vy, wz

    def _measure(self, x, y, yaw, rec) -> bool:
        """Live-scan door (door["measure"]): move the approach / door / exit points onto the MEASURED centreline.
        False = edges not clear (not aligned)."""
        i = self.i
        j = next(k for k in range(i + 1, len(self.pts)) if self.tags[k] == "door")
        ke = next((k for k in range(j + 1, len(self.pts)) if self.tags[k] == "exit"), None)
        guess = rec["map_centre"]
        ax, ay = self.pts[i]
        nx, ny = guess[0] - ax, guess[1] - ay
        k_ = math.hypot(nx, ny) or 1.0
        d, why = self.door["measure"](x, y, yaw, tuple(guess), (nx / k_, ny / k_))
        if d is None:
            rec["measure_fails"] += 1
            rec["measure_why"] = why
            return False
        cx, cy = d.centre
        mx, my = d.normal
        if mx * nx + my * ny < 0:
            mx, my = -mx, -my
        L = self.door.get("approach_m", math.dist(self.pts[i], self.pts[j]))
        le = L if ke is None else math.dist(self.pts[j], self.pts[ke])
        self.pts[i] = (cx - mx * L, cy - my * L)
        self.pts[j] = (cx, cy)
        if ke is not None:
            self.pts[ke] = (cx + mx * le, cy + my * le)
        rec["source"], rec["measured_centre"] = "scan", [round(cx, 4), round(cy, 4)]
        rec["measured_width"] = d.width
        return True

    def _passed(self, x, y) -> bool:
        tx, ty = self.pts[self.i]
        if math.hypot(tx - x, ty - y) < self.adv:
            return True
        if self.k_ct <= 0:
            return False
        ax, ay = self.pts[self.i - 1]
        sx, sy = tx - ax, ty - ay
        L2 = sx * sx + sy * sy
        return L2 > 1e-12 and ((x - ax) * sx + (y - ay) * sy) / L2 >= 1.0   # beyond the segment's end


def _offset(p, a, b) -> float:
    ux, uy = b[0] - a[0], b[1] - a[1]
    L = math.hypot(ux, uy)
    if L < 1e-9:
        return math.dist(p, a)
    return abs((p[0] - a[0]) * uy - (p[1] - a[1]) * ux) / L
