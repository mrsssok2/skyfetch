"""Door centreline from the live lidar scan, and the gate that decides whether the drone may cross (flag
door_align_crossing; user 2026-12-20 after S3 explore run 1, decisions 2 and 3):

  2) At the alignment point (door_approach_m before the door) the two door edges are measured in the live 2D lidar
     scan and that centreline is used (the SLAM map put door centres up to 0.07 m off). If both edges are not seen
     clearly, the door counts as NOT aligned.
  3) Never cross a door unaligned: if alignment fails, hover, re-measure once; then the door is failed
     (Flight.door_failed) and the mission tries another route or stops and reports.

measure_door: in the door frame of the map's guess (normal n along the travel, lateral t), the wall's near face is
fitted (total least squares) to the returns beside the door; the opening is the largest gap between wall returns
(face + jamb inner faces) inside the window. An edge is CLEAR when the wall continues beside it (>= door_scan_min_pts
returns within 0.4 m), the next ray towards the opening went through it and returned from beyond the wall, and the
edge is pinned to door_scan_edge_tol_m (a return on the jamb's inner face pins it exactly; otherwise it lies between
the last face return and the next ray's face crossing: midpoint, half that spacing as the uncertainty).
"""
from __future__ import annotations

import math

from skyfetch_core.doors import Doorway

BEYOND_M = 0.35          # a return this far behind the wall's near face went through the opening
SIDE_INNER_M = 0.6       # returns at least this far (laterally) from the guessed centre are "beside the door"


def lidar_angles(n: int = 360, amin: float = -3.14159, amax: float = 3.14159) -> list[float]:
    """Beam angles of the S3 lidar (sim/models/x500_skyfetch_lidar: 360 samples, -3.14159..3.14159; gz spacing =
    (max - min) / (samples - 1))."""
    return [amin + (amax - amin) * i / (n - 1) for i in range(n)]


def scan_rects(rects, x: float, y: float, angles, rmin: float = 0.2, rmax: float = 8.0) -> list[float]:
    """Exact 2D ray cast against axis-aligned rectangles (x0, x1, y0, y1); math.inf = no return (mocks / tests)."""
    out = []
    for a in angles:
        dx, dy = math.cos(a), math.sin(a)
        best = math.inf
        for x0, x1, y0, y1 in rects:
            t0, t1 = -math.inf, math.inf
            ok = True
            for o, d, lo, hi in ((x, dx, x0, x1), (y, dy, y0, y1)):
                if abs(d) < 1e-12:
                    if not lo <= o <= hi:
                        ok = False
                        break
                else:
                    ta, tb = (lo - o) / d, (hi - o) / d
                    t0, t1 = max(t0, min(ta, tb)), min(t1, max(ta, tb))
            if ok and t0 <= t1 and t1 >= 0:
                hit = t0 if t0 >= 0 else 0.0
                best = min(best, hit)
        out.append(best if rmin <= best <= rmax else math.inf)
    return out


def measure_door(x: float, y: float, angles, ranges, centre, normal, u: dict):
    """Scan taken at (x, y) (beam angles in the world frame) + the map's door guess -> (Doorway, "") or (None, why)."""
    win, band, npts = u["door_scan_window_m"], u["door_scan_face_band_m"], u["door_scan_min_pts"]
    etol, shift = u["door_scan_edge_tol_m"], u["door_scan_max_shift_m"]
    wmin, wmax = u["door_min_width_m"], u["door_narrow_m"]
    k = math.hypot(*normal) or 1.0
    nx, ny = normal[0] / k, normal[1] / k
    tx, ty = -ny, nx
    cx, cy = centre
    rays = []                                                    # (dir x, dir y, r, px, py)
    for a, r in zip(angles, ranges):
        dx, dy = math.cos(a), math.sin(a)
        if math.isfinite(r):
            rays.append((dx, dy, r, x + dx * r, y + dy * r))
        else:
            rays.append((dx, dy, r, None, None))

    # 1) the wall's near face from the returns beside the door, on both sides
    side = []
    for dx, dy, r, px, py in rays:
        if px is None:
            continue
        a_, s_ = (px - cx) * nx + (py - cy) * ny, (px - cx) * tx + (py - cy) * ty
        if SIDE_INNER_M <= abs(s_) <= win and abs(a_) <= BEYOND_M:
            side.append((a_, s_, px, py))
    if not side:
        return None, "wall not seen beside the door"

    def fit(pts):
        mx_, my_ = sum(p[2] for p in pts) / len(pts), sum(p[3] for p in pts) / len(pts)
        sxx = sum((p[2] - mx_) ** 2 for p in pts)
        syy = sum((p[3] - my_) ** 2 for p in pts)
        sxy = sum((p[2] - mx_) * (p[3] - my_) for p in pts)
        th = 0.5 * math.atan2(2 * sxy, sxx - syy)                # principal direction = the wall line
        dx_, dy_ = math.cos(th), math.sin(th)
        if dx_ * tx + dy_ * ty < 0:
            dx_, dy_ = -dx_, -dy_
        n_x, n_y = dy_, -dx_
        if n_x * nx + n_y * ny < 0:
            n_x, n_y = -n_x, -n_y
        return mx_, my_, dx_, dy_, n_x, n_y

    mx, my, ddx, ddy, n2x, n2y = fit(side)                       # the guessed normal may be a few deg off:
    face = side                                                  # fit, keep the returns on the line, refit
    for _ in range(2):
        face = [p for p in side if abs((p[2] - mx) * n2x + (p[3] - my) * n2y) <= band]
        left, right = sum(1 for p in face if p[1] < 0), sum(1 for p in face if p[1] > 0)
        if left < npts or right < npts:
            return None, f"wall not seen on both sides of the door ({left} / {right} returns)"
        mx, my, ddx, ddy, n2x, n2y = fit(face)
    s0 = (cx - mx) * ddx + (cy - my) * ddy                       # lateral coordinates relative to the guess

    def along(px, py):
        return (px - mx) * n2x + (py - my) * n2y

    def lat(px, py):
        return (px - mx) * ddx + (py - my) * ddy - s0

    # 2) wall returns (near face + jamb inner faces) and the opening = their largest lateral gap in the window
    wall = []                                                    # (s, a, ray index)
    for i, (dx, dy, r, px, py) in enumerate(rays):
        if px is None:
            continue
        a_, s_ = along(px, py), lat(px, py)
        if -band <= a_ <= BEYOND_M and abs(s_) <= win:
            wall.append((s_, a_, i))
    wall.sort()
    if len(wall) < 2:
        return None, "no wall returns in the window"
    gi = max(range(len(wall) - 1), key=lambda j: wall[j + 1][0] - wall[j][0])
    eL, eR = wall[gi], wall[gi + 1]

    # 3) rays crossing the face line inside the opening
    ao = along(x, y)
    on_wall = {i for _, _, i in wall}                            # rays ending on the face / a jamb are not openings
    cross = []                                                   # (s at the face line, ray index, through?, finite?)
    for i, (dx, dy, r, px, py) in enumerate(rays):
        dn = dx * n2x + dy * n2y
        if dn <= 1e-6 or i in on_wall:
            continue
        lam = -ao / dn
        s_c = lat(x + dx * lam, y + dy * lam)
        if eL[0] < s_c < eR[0]:
            through = px is None or along(px, py) > BEYOND_M
            cross.append((s_c, i, through, px is not None))
    if sum(1 for c in cross if c[2] and c[3]) < 3:
        return None, "opening not seen (fewer than 3 returns through it)"

    def edge(e, side_sign):
        s_e, a_e, i_e = e
        beside = sum(1 for s_, a_, i in wall if abs(a_) <= band and 0 < (s_e - s_) * side_sign <= 0.4)
        if beside < npts:
            return None, f"{'left' if side_sign > 0 else 'right'} edge not clear: wall not seen beside it ({beside})"
        nxt = min(cross, key=lambda c: (c[0] - s_e) * side_sign) if cross else None
        if nxt is None or not nxt[3] or not nxt[2]:
            return None, f"{'left' if side_sign > 0 else 'right'} edge not clear: no return through the opening next to it"
        jamb = [s_ for s_, a_, i in wall if a_ > band and abs(s_ - s_e) <= etol]
        if jamb:                                                 # returns on the jamb's inner face: the edge itself
            return (sum(jamb) / len(jamb), 0.0), ""
        unc = abs(nxt[0] - s_e) / 2
        if unc > etol:
            return None, f"{'left' if side_sign > 0 else 'right'} edge not clear: +-{unc:.3f} m"
        return ((s_e + nxt[0]) / 2, unc), ""

    l, why = edge(eL, +1)
    if l is None:
        return None, why
    r_, why = edge(eR, -1)
    if r_ is None:
        return None, why
    width = r_[0] - l[0]
    if not wmin <= width <= wmax:
        return None, f"width {width:.3f} m not a door ({wmin}-{wmax})"
    mid = (l[0] + r_[0]) / 2
    if abs(mid) > shift:
        return None, f"shift {mid:.3f} m from the map's door > {shift}"
    # centreline through the opening's middle along the fitted normal; keep the map's along-position
    fx, fy = mx + ddx * (s0 + mid), my + ddy * (s0 + mid)
    off = (cx - fx) * n2x + (cy - fy) * n2y
    c2 = (fx + n2x * off, fy + n2y * off)
    return Doorway((round(c2[0], 4), round(c2[1], 4)), (n2x, n2y), round(width, 4)), ""


class DoorGate:
    """Flight.gate for door crossings. Flight calls at(t, st, path) while its carrot sits on an "approach" or
    "realign" waypoint (path[0]; path[1] = door centre, path[2] = exit; waypoint[5] = the map's door dict).
    Returns ("wait", None) | ("go", None) | ("replace", [realign, centre, exit]) | ("fail", why).

    approach: wait until the drone is within arrive_tol_m (max door_align_max_s), hover door_scan_settle_s, measure
    on a scan taken after that -> realign point = the drone's along-position on the MEASURED centreline (a sideways
    move), centre and exit on it. realign: wait until within door_align_tol_m (max door_align_max_s) -> go.
    Any failure: event door_retry, hover, settle, re-measure once; a second failure -> "fail" (never crossed)."""

    def __init__(self, u: dict, scan_fn, ev):
        self.u, self.scan_fn, self.ev = u, scan_fn, ev
        self.cur = None
        self.attempt = 1

    @property
    def active(self) -> bool:
        return self.cur is not None

    def _retry(self, t: float, why: str):
        c = self.cur
        if c["attempt"] >= 2:
            self.cur = None
            return "fail", why
        self.ev("door_retry", why)
        c.update(attempt=2, phase="settle", ts=t)
        self.attempt = 2
        return "wait", None

    def at(self, t: float, st, path, heading: float | None = None):
        tgt = path[0]
        tag, door = tgt[4], (tgt[5] if len(tgt) > 5 else None)
        if door is None:
            return "fail", "door waypoint without door data"
        if self.cur is None or self.cur["door"] is not door:
            self.cur = {"door": door, "phase": "arrive", "t0": t, "attempt": 1}
            self.attempt = 1
        c, u = self.cur, self.u
        d = math.hypot(st.x - tgt[0], st.y - tgt[1])
        n0 = door["normal"]
        yaw_err = 0.0 if heading is None else abs((heading - math.atan2(n0[1], n0[0]) + math.pi) % (2 * math.pi) - math.pi)
        facing = yaw_err <= math.radians(u.get("door_yaw_tol_deg", 180.0))
        if c["phase"] == "arrive":
            if d <= u["arrive_tol_m"] and facing:      # there AND turned to the door (Flight turns it, INC-11)
                c.update(phase="settle", ts=t)
            elif t - c["t0"] > u["door_align_max_s"]:
                return self._retry(t, f"approach point not reached ({d:.3f} m, heading off {math.degrees(yaw_err):.0f} deg)")
            else:
                return "wait", None
        if c["phase"] == "settle":
            if not facing:                               # still turning: restart the settle time
                c["ts"] = t
                return "wait", None
            gap = (door["centre"][0] - st.x) * n0[0] + (door["centre"][1] - st.y) * n0[1]
            if gap < 0.8 * u.get("door_approach_min_m", 1.0):          # safety net (explore run 2, INC-10)
                self.cur = None
                return "fail", f"too close to the door to measure ({gap:.2f} m before it)"
            sc = self.scan_fn()
            if sc is None or sc[0] < c["ts"] + u["door_scan_settle_s"]:
                if t - c["ts"] > u["door_scan_settle_s"] + 3.0:
                    return self._retry(t, "no fresh lidar scan")
                return "wait", None
            m, why = measure_door(sc[1], sc[2], sc[3], sc[4], door["centre"], door["normal"], u)
            if m is None:
                return self._retry(t, why)
            n = m.normal
            al = (st.x - m.centre[0]) * n[0] + (st.y - m.centre[1]) * n[1]
            ex = math.dist(path[2][:2], path[1][:2]) if len(path) > 2 else u["door_approach_m"]
            v, tol = u["door_cross_speed_mps"], u["door_align_tol_m"]
            new = [(m.centre[0] + n[0] * al, m.centre[1] + n[1] * al, None, tol, "realign", door),
                   (m.centre[0], m.centre[1], v, None, "door"),
                   (m.centre[0] + n[0] * ex, m.centre[1] + n[1] * ex, v, None, "exit")]
            self.ev("door_measured", f"{m.centre[0]:.3f},{m.centre[1]:.3f},{m.width:.3f}")
            c.update(phase="realign", t0=t)
            return "replace", new
        if c["phase"] == "realign":
            if d <= u["door_align_tol_m"]:
                self.ev("door_aligned", f"{d:.3f}")
                self.cur = None
                return "go", None
            if t - c["t0"] > u["door_align_max_s"]:
                return self._retry(t, f"not aligned on the measured centreline ({d:.3f} m)")
            return "wait", None
        return "wait", None
