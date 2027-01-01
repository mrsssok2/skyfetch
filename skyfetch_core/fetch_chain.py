"""S5c full fetch chain, hexapod phase (flag ugv_fetch_chain; user-approved plan 2026-12-21, design.md §12.18).

Phase split (the procedure the held-out mission runs use): the drone phase (4 ms) ends landed + disarmed and writes a
HANDOFF (its result, its target ESTIMATE, its saved map, the low objects its depth camera recorded, its own pose); the
hexapod phase (1 ms) gets only that handoff. Here: the ROS-free sequence the hexapod runs on a PORT (the Gazebo runner
scripts/s5c_hexapod.py or the mock skyfetch_mock/chain.py):

  gate (drone landed + disarmed, else never move) -> standoff pose (object in the grasp zone) -> route on the drone's
  map -> teleport-walk out -> wrist servo -> top-down grasp -> verify (fingers) -> carry home in small teleport steps,
  arm in the lift pose -> put down at home -> open -> fold -> back off.

Decisions use only the handoff and the robot's own sensors (pose, fingers, wrist camera). port.measure() is the ground
truth object pose in the base frame, used ONLY to report slip, never to decide.
"""
from __future__ import annotations

import math
import time

from skyfetch_core import grasp_topdown as T
from skyfetch_core import grid as G
from skyfetch_core import world_spec as W
from skyfetch_core.planner import nearest_passable, path_length

FOUND, FETCHED = "FOUND", "FETCHED"
GRIP_CLOSE, GRIP_OPEN = -3.0, 2.0


def grid_from(d: dict) -> G.Grid:
    g = G.Grid(d["w"], d["h"], d["res"], tuple(d["origin"]))
    g.cells = list(d["cells"])
    return g


def valid_xy(xy) -> bool:
    """A usable hand-off position: two finite numbers inside the world."""
    from skyfetch_core import world_spec as W
    try:
        x, y = float(xy[0]), float(xy[1])
    except (TypeError, ValueError, IndexError):
        return False
    return math.isfinite(x) and math.isfinite(y) and 0.0 <= x <= W.SIZE and 0.0 <= y <= W.SIZE


def make_handoff(drone: dict, ask: dict, own_position: bool = False) -> dict:
    """Handoff from the drone phase's result (mission_node explore.json or the mock). Only what the robots know.
    own_position (flag handoff_own_position, INC-2026-12-23-02): the position is the mission's own confirmed track
    (found_xy), never the scoring watcher's; FOUND without a valid one is not claimed (FAILED_NO_POSITION)."""
    t = drone.get("target") or {}
    result, est = drone["result"], t.get("estimate_xy")
    if own_position:
        est = drone.get("found_xy")
        if result == FOUND and not valid_xy(est):
            result, est = "FAILED_NO_POSITION", None
    return {"result": result, "ask": {"class": ask["class"], "color": ask.get("color")},
            "estimate": est, "map": drone["map"], "low_cells": drone.get("low_cells") or [],
            "people": drone.get("people") or [],
            "drone": {"xy": drone["drone_xy"], "landed": bool(drone["landed"]), "armed": bool(drone["armed"])}}


def may_move(h: dict) -> tuple[bool, str]:
    """uav_ugv rule (safety.yaml uav_ugv.min_horizontal_m while airborne): the hexapod moves only after the drone
    has landed and disarmed."""
    d = h["drone"]
    if not d["landed"] or d["armed"]:
        return False, "drone not landed + disarmed"
    return True, ""


def blocked_for_hexapod(g: G.Grid, h: dict, cfg: dict, exclude_xy=None, unknown_blocked: bool = False,
                        people: bool = False) -> list[bool]:
    """unknown_blocked (flag ugv_unknown_blocked): unknown cells count as walls, with the same clearance.
    people (flag people_input): a disc of ugv.person_keepout_m around every person in the handoff."""
    c, u = cfg["fetch_chain"], cfg["ugv"]
    if unknown_blocked:
        g2 = g.copy()
        g2.cells = [G.OCC if v == G.UNKNOWN else v for v in g.cells]
        g = g2
    discs = [(h["drone"]["xy"][0], h["drone"]["xy"][1], c["drone_keepout_m"])]
    for x, y, *_ in h["low_cells"]:
        if exclude_xy is not None and math.hypot(x - exclude_xy[0], y - exclude_xy[1]) <= c["target_exclude_m"]:
            continue
        if math.hypot(x - W.HOME[0], y - W.HOME[1]) <= c["self_exclude_m"]:
            continue                                  # the hexapod itself, seen by the drone while standing at home
        discs.append((x, y, c["low_keepout_m"]))
    if people:
        discs += [(p[0], p[1], u["person_keepout_m"]) for p in h.get("people") or []]
    return G.blocked_mask(g, u["clearance_m"], unknown_blocked=False, discs=discs)


def _route(g, blocked, start, goal):
    b = list(blocked)
    s = g.to_cell(*start)
    if not g.inside(*s):
        return None
    b[s[1] * g.w + s[0]] = False
    gc = g.to_cell(*goal)
    if not g.inside(*gc) or b[gc[1] * g.w + gc[0]]:
        return None
    cells = G.astar(g, b, s, gc)
    if cells is None:
        return None
    pts = [tuple(p) for p in G.smooth(g, b, cells, start)]
    pts = pts[:-1] if len(pts) > 1 else pts
    return pts + [tuple(goal)]                              # the exact goal (inside the goal cell)


def _route_d(g, blocked, start, goal, doors_u=None):
    """_route, then (flag ugv_door_crossing) rebuilt through doors on their centrelines; None if a door fails."""
    pts = _route(g, blocked, start, goal)
    if pts is None or doors_u is None:
        return pts
    from skyfetch_core.ugv_doors import door_route
    wp, _ = door_route(g, blocked, pts, doors_u)
    return wp


def standoff(g, blocked, start, est, cls, n_yaw: int = 24, doors_u=None):
    """Base pose (x, y, yaw) putting the ESTIMATE at the class's grasp zone, reachable on the map; shortest route."""
    z = T.zone(cls)
    best = None
    for k in range(n_yaw):
        yaw = -math.pi + 2 * math.pi * k / n_yaw
        x, y, _ = T.base_pose_for(est, z, yaw)
        pts = _route_d(g, blocked, start, (x, y), doors_u)
        if pts is None:
            continue
        L = path_length(pts)
        if best is None or L < best[1]:
            best = ((x, y, yaw), L, pts)
    return best


def standoff_exists(g, blocked, start, est, cls, n_yaw: int = 24, doors_u=None) -> bool:
    """Same feasibility as standoff() (some yaw gives a route, door routes included), but fast: plain routes for every
    yaw first, then the door rebuild only in plain-length order until one works (the drone's in-flight check)."""
    z = T.zone(cls)
    cands = []
    for k in range(n_yaw):
        yaw = -math.pi + 2 * math.pi * k / n_yaw
        x, y, _ = T.base_pose_for(est, z, yaw)
        pts = _route(g, blocked, start, (x, y))
        if pts is not None:
            cands.append((path_length(pts), pts))
    if doors_u is None:
        return bool(cands)
    from skyfetch_core.ugv_doors import door_route
    for _, pts in sorted(cands, key=lambda c: c[0]):
        if door_route(g, blocked, pts, doors_u)[0] is not None:
            return True
    return False


def putdown_pose(g, blocked, start, aim_xy, yaw_now, n_yaw: int = 24, doors_u=None):
    """Base pose putting the HELD object (at aim_xy in the base frame) on the home centre; the current yaw first."""
    yaws = [yaw_now] + [yaw_now + 2 * math.pi * k / n_yaw * s for k in range(1, n_yaw // 2 + 1) for s in (1, -1)]
    for yaw in yaws:
        x, y, _ = T.base_pose_for(W.HOME, aim_xy, yaw)
        pts = _route_d(g, blocked, start, (x, y), doors_u)
        if pts is not None:
            return (x, y, _wrap(yaw)), pts
    return None, None


def _pts_rec(pts):
    return [[round(p[0], 3), round(p[1], 3)] + ([p[2]] if len(p) > 2 and p[2] else []) for p in pts]


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def steps(pts, step_m: float):
    """Points every <= step_m along the polyline (the first point excluded, the last included)."""
    out = []
    for a, b in zip(pts, pts[1:]):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, math.ceil(d / step_m - 1e-9))
        out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
    return out


def yaw_steps(y0: float, y1: float, step: float):
    d = _wrap(y1 - y0)
    n = max(1, math.ceil(abs(d) / step - 1e-9)) if abs(d) > 1e-9 else 0
    return [_wrap(y0 + d * k / n) for k in range(1, n + 1)]


YAW_CLASSES = ("mini_toolbox",)       # classes whose grasp needs the object's yaw (flag ugv_wrist_yaw)


def yaw_classes(flags=None) -> tuple:
    """+ the small box (square, 90 deg) with flag wrist_yaw_square (INC-2026-12-22-14: edge grip at 42 deg)."""
    from skyfetch_core.flags import flag
    return YAW_CLASSES + (("small_box",) if flag("wrist_yaw_square", overrides=flags) else ())


class Chain:
    """One hexapod phase on a port. run(handoff) -> record (result, phases with sim + wall times, slip, routes)."""

    def __init__(self, port, cfg: dict, safety_cfg: dict | None = None, flags: dict | None = None):
        from skyfetch_core.flags import flag
        self.p, self.cfg = port, cfg
        self.c, self.u = cfg["fetch_chain"], cfg["ugv"]
        self.doors_u = self.u if flag("ugv_door_crossing", overrides=flags) else None
        self.wrist_yaw = flag("ugv_wrist_yaw", overrides=flags)              # toolbox handle yaw + re-view
        self.yaw_classes = yaw_classes(flags)
        self.grip_check = flag("grip_width_regrasp", overrides=flags)        # INC-2026-12-22-14
        self.settle = flag("put_down_settle", overrides=flags)              # S7 m01 tip-over (signal NOT valid in Gazebo)
        self._swing_ref = None
        self.held_per_class = flag("held_check_per_class", overrides=flags)
        self.unknown_blocked = flag("ugv_unknown_blocked", overrides=flags)    # unknown cells = walls (user 2026-12-22)
        self.people = flag("people_input", overrides=flags)                    # person discs from the handoff
        self.smoothing = flag("carry_cmd_smoothing", overrides=flags)          # tried, not forced (cone)
        self.fingers_first = flag("held_check_fingers_first", overrides=flags)   # INC-2026-12-22-11
        self.guard = None                                                      # own-lidar stop guard (user 2026-12-22)
        if flag("ugv_lidar_stop_guard", overrides=flags):
            from skyfetch_core.config import safety
            self.guard = (safety_cfg or safety())["ugv_lidar_guard"]
        self._door_fail = None
        self.rec = {"phases": [], "events": [], "slip": [], "routes": {}}
        self._ph = None

    # ---- bookkeeping --------------------------------------------------------------------------------------------
    def _phase(self, name):
        now, w = self.p.now(), time.time()
        if self._ph is not None:
            n, t0, w0 = self._ph
            self.rec["phases"].append({"phase": n, "start_s": round(t0, 2), "sim_s": round(now - t0, 2),   # start_s: film labels
                                      "wall_s": round(w - w0, 2)})
        self._ph = (name, now, w) if name else None

    def _ev(self, kind, detail=""):
        self.rec["events"].append((round(self.p.now(), 2), kind, detail))

    def _finish(self, result, why=""):
        self._phase(None)
        self.rec["result"], self.rec["why"] = result, why
        return self.rec

    # ---- motion -------------------------------------------------------------------------------------------------
    def _walk(self, pts, yaw, step_m, speed, holding=False):
        """Teleport walk along pts. Flag ugv_door_crossing: at each 'approach' point the door is measured in the
        hexapod's own lidar scan and the door / exit points move onto the measured centreline (self._door_fail set
        and False returned when the edges are not clear twice: never crossed)."""
        dt = step_m / speed
        pts = [tuple(p) for p in pts]
        i = 1
        while i < len(pts):
            for x, y in steps([pts[i - 1][:2], pts[i][:2]], step_m):
                if not self._guard_ok(x, y):
                    return False
                self.p.teleport(x, y, yaw)
                self.p.wait(dt)
                if holding and not self._held():
                    return False
            if self.doors_u is not None and len(pts[i]) > 2 and pts[i][2] == "approach" \
                    and hasattr(self.p, "measure_door"):
                if not self._door_teleport(pts, i, yaw, step_m, dt):
                    return False
            i += 1
        return True

    def _guard_ok(self, x, y) -> bool:
        """Flag ugv_lidar_stop_guard, teleport walk: before each step, the robot's OWN scan must show nothing ahead
        (in the step's direction) within footprint + margin. Otherwise the walk stops for good (FAILED_LIDAR_STOP)."""
        if self.guard is None:
            return True
        from skyfetch_core.lidar_guard import check
        x0, y0, yaw = self.p.pose()
        sc = self.p.own_scan()
        if sc is None:
            self._door_fail = ("FAILED_LIDAR_STOP", "lidar guard: no fresh scan (never walk blind)")
            self._ev("lidar_stop", "no scan")
            return False
        g = check(x0, y0, yaw, (x - x0, y - y0), sc[0], sc[1], self.guard)
        if g["stop"]:
            self.rec["lidar_stop"] = dict(g, xy=[round(x0, 3), round(y0, 3)])
            self._door_fail = ("FAILED_LIDAR_STOP", f"own lidar: obstacle {g['nearest_ahead_m']} m ahead")
            self._ev("lidar_stop", f"{x0:.2f},{y0:.2f} ahead {g['nearest_ahead_m']}")
            return False
        return True

    def _door_teleport(self, pts, i, yaw, step_m, dt) -> bool:
        u = self.doors_u
        j = next(k for k in range(i + 1, len(pts)) if len(pts[k]) > 2 and pts[k][2] == "door")
        ke = next((k for k in range(j + 1, len(pts)) if len(pts[k]) > 2 and pts[k][2] == "exit"), None)
        a, c = pts[i][:2], pts[j][:2]
        nx, ny = c[0] - a[0], c[1] - a[1]
        k_ = math.hypot(nx, ny) or 1.0
        nx, ny = nx / k_, ny / k_
        rec = {"map_centre": [round(c[0], 3), round(c[1], 3)], "source": "map", "measured_centre": None,
               "measure_fails": 0, "measure_why": "", "aligned": False, "offset_m": None, "mode": "teleport"}
        self.rec.setdefault("door_scans", []).append(rec)
        d = None
        while d is None:
            self.p.wait(u["door_settle_s"])
            x, y, yw = self.p.pose()
            d, why = self.p.measure_door(x, y, yw, tuple(c), (nx, ny))
            if d is None:
                rec["measure_fails"] += 1
                rec["measure_why"] = why
                if rec["measure_fails"] >= 2:
                    self._door_fail = ("FAILED_DOOR_NOT_MEASURED", f"door not measured: {why} (twice)")
                    self._ev("door_not_measured", why)
                    return False
        cx, cy = d.centre
        mx, my = d.normal
        if mx * nx + my * ny < 0:
            mx, my = -mx, -my
        L = math.dist(a, c)
        le = math.dist(c, pts[ke][:2]) if ke is not None else L
        na = (cx - mx * L, cy - my * L)
        for x, y in steps([self.p.pose()[:2], na], step_m):       # onto the measured centreline
            if not self._guard_ok(x, y):
                return False
            self.p.teleport(x, y, yaw)
            self.p.wait(dt)
        pts[i] = (na[0], na[1], "approach")
        pts[j] = (cx, cy, "door")
        if ke is not None:
            pts[ke] = (cx + mx * le, cy + my * le, "exit")
        x, y, _ = self.p.pose()
        off = abs((x - na[0]) * my - (y - na[1]) * mx)
        rec.update(source="scan", measured_centre=[round(cx, 4), round(cy, 4)], measured_width=d.width,
                   offset_m=round(off, 4), aligned=off <= u["door_align_tol_m"])
        if not rec["aligned"]:
            self._door_fail = ("FAILED_DOOR_NOT_ALIGNED", f"offset {off:.3f} m after the teleport")
            return False
        return True

    def _door_kw(self):
        """Follower settings for the walk (flag ugv_door_crossing), None = the plain pure-pursuit walk."""
        if self.doors_u is None:
            return None
        u = self.doors_u
        sm = {"smooth_tau": u["carry_smooth_tau_s"], "accel": u["carry_accel_mps2"]} if self.smoothing else {}
        return {**sm, "k_ct": u["cross_track_k"], "arrive_tol": u["door_arrive_tol_m"], "align_tol": u["door_align_tol_m"],
                "settle_s": u["door_settle_s"], "max_s": u["door_align_max_s"], "approach_m": u["door_approach_m"],
                "measure": getattr(self.p, "measure_door", None)}

    def _turn(self, yaw_to, holding=False):
        x, y, yaw = self.p.pose()
        dt = self.c["yaw_step_rad"] * 0.26 / (self.u["carry_speed_mps"] if holding else self.u["speed_mps"])
        for yy in yaw_steps(yaw, yaw_to, self.c["yaw_step_rad"]):
            self.p.teleport(x, y, yy)
            self.p.wait(dt)
            if holding and not self._held():
                return False
        return True

    def _held(self) -> bool:
        m = self.p.measure()                         # REPORT ONLY
        if m is not None and self._m0 is not None:
            self.rec["slip"].append(round(math.dist(m, self._m0), 4))
        if self.held_per_class:
            from skyfetch_core import held_check as HC
            ok = HC.fingers_match(self.cls, self.p.fingers())
        else:
            ok = T.fingers_apart(self.p.fingers(), self.cls)
        if not ok:
            self._ev("drop_detected", "fingers closed")
        return ok

    # ---- the sequence -------------------------------------------------------------------------------------------
    def run(self, h: dict) -> dict:
        self.rec["drone_result"] = h["result"]
        if h["result"] != FOUND:
            self._ev("no_fetch", f"drone {h['result']}")
            return self._finish(h["result"], "the drone phase did not report FOUND: the hexapod does not move")
        ok, why = may_move(h)
        if not ok:
            self._ev("uav_ugv_wait", why)
            return self._finish("FAILED_UAV_NOT_LANDED", why)
        self.cls = h["ask"]["class"]
        if not valid_xy(h.get("estimate")):                 # INC-2026-12-23-02: never crash on a missing position
            self._ev("no_position", str(h.get("estimate")))
            return self._finish("FAILED_NO_POSITION", "the drone's FOUND carries no valid position: the hexapod does not move")
        est = tuple(h["estimate"][:2])
        g = grid_from(h["map"])
        blocked = blocked_for_hexapod(g, h, self.cfg, exclude_xy=est, unknown_blocked=self.unknown_blocked, people=self.people)
        x0, y0, yaw0 = self.p.pose()
        self._phase("nav_out")
        so = standoff(g, blocked, (x0, y0), est, self.cls, doors_u=self.doors_u)
        if so is None:
            return self._finish("FAILED_NO_PATH", "no reachable standoff pose on the drone's map")
        (sx, sy, syaw), L, pts = so
        self.rec["routes"]["out"] = {"pts": _pts_rec(pts), "length_m": round(L, 3),
                                     "standoff": [round(sx, 3), round(sy, 3), round(syaw, 3)]}
        self._turn(syaw)
        self._door_fail = None
        if not self._walk(pts, syaw, self.c["step_out_m"], self.u["speed_mps"]) and self._door_fail:
            return self._finish(*self._door_fail)
        self._m0 = None
        aim = T.zone(self.cls)
        for k in range(self.u["max_grasp_tries"]):
            self._phase("servo")
            s = self.p.servo(self.cls, aim)
            self.rec.setdefault("servo", []).append({k2: s.get(k2) for k2 in ("ok", "code", "steps", "xy")})
            if not s["ok"]:
                self._ev("servo_failed", s.get("code", ""))
                return self._finish("FAILED_SERVO", s.get("code", ""))
            aim = tuple(s["xy"])
            roll = 0.0
            if self.wrist_yaw and self.cls in self.yaw_classes:
                self._phase("wrist_yaw")
                wy = self.p.wrist_yaw(self.cls, aim)
                self.rec["wrist_yaw"] = wy
                if not wy.get("ok"):
                    self._ev("yaw_unknown", wy.get("why", ""))
                    return self._finish("FAILED_YAW_UNKNOWN", wy.get("why", ""))
                roll = float(wy["roll"])
            self.rec["grasp_plan_roll"] = roll
            self._phase("grasp")
            pl = T.plan(self.cls, aim, roll=roll)
            if not pl["ok"]:
                return self._finish("FAILED_NO_GRASP_PLAN", pl["reason"])
            if self._grasp(pl):
                break
            self._ev("grasp_retry", str(k + 1))
        else:
            return self._finish("FAILED_GRASP", f"{self.u['max_grasp_tries']} tries")
        self._m0 = self.p.measure()
        if self.settle:                                          # reference: the object at rest just after the lift
            from skyfetch_core import settle as ST
            self.p.wait(1.0)
            self._swing_ref = ST.blank_centroid(self.p.swing_frame()[1])
        self._phase("carry")
        x, y, yaw = self.p.pose()
        blocked_c = blocked_for_hexapod(g, h, self.cfg, exclude_xy=(x, y), unknown_blocked=self.unknown_blocked, people=self.people)
        pose, pts = putdown_pose(g, blocked_c, (x, y), aim, yaw, doors_u=self.doors_u)
        if pose is None:
            return self._finish("FAILED_NO_PATH_HOME", "no route home on the drone's map")
        self.rec["routes"]["carry"] = {"pts": _pts_rec(pts),
                                       "length_m": round(path_length(pts), 3), "putdown_base": [round(v, 3) for v in pose]}
        if self.c.get("carry_mode", "teleport") == "walk":      # design.md §12.19: the carry walks for real
            if abs(_wrap(pose[2] - yaw)) > 1e-6:
                return self._finish("FAILED_NO_PATH_HOME", "walking carry keeps the heading: no put-down pose at it")
            self.rec["walk"] = self.p.walk(pts, yaw, self.u["carry_speed_mps"], door=self._door_kw(), guard=self.guard)
            why_ = self.rec["walk"].get("abort_why") or ""
            if self.rec["walk"].get("no_odometry"):            # never walk blind: an infrastructure failure, reported
                self._ev("no_odometry", "carry walk")
                return self._finish("FAILED_INFRA_NO_ODOMETRY", "no odometry for the carry walk (walking blind refused)")
            if self.rec["walk"].get("aborted") and why_.startswith("lidar"):
                self._ev("lidar_stop", why_)
                return self._finish("FAILED_LIDAR_STOP", why_)
            if self.rec["walk"].get("aborted") and ("not aligned" in why_ or "not measured" in why_):
                self._ev("door_not_aligned", why_)
                return self._finish("FAILED_DOOR_NOT_MEASURED" if "not measured" in why_ else
                                    "FAILED_DOOR_NOT_ALIGNED", why_)
            if not self.rec["walk"].get("done"):
                self._ev("walk_incomplete", str({k: v for k, v in self.rec["walk"].items() if k != "rows"}))
        else:
            if abs(_wrap(pose[2] - yaw)) > 1e-6 and not self._turn(pose[2], holding=True):
                return self._finish("FAILED_DROPPED", "dropped while turning")
            if not self._walk(pts, pose[2], self.c["step_carry_m"], self.u["carry_speed_mps"], holding=True):
                if self._door_fail:
                    return self._finish(*self._door_fail)
                return self._finish("FAILED_DROPPED", "dropped while carrying")
        self._phase("held_check")                                # robot's own evidence, before the put-down
        hc = self.p.held_check(self.cls, per_class=self.held_per_class, fingers_first=self.fingers_first)
        self.rec["held_check"] = hc
        if not hc.get("held"):
            self._ev("drop_detected", "wrist camera: not held")
            return self._finish("FAILED_DROPPED", "the wrist look after the carry does not show the object held")
        self._ev("held_confirmed", hc.get("why", ""))
        self._phase("put_down")
        if self.settle:
            self._settle()
        self._put_down(pl)
        cf = self.p.confirm_put_down(self.cls, aim)
        self.rec["put_down_check"] = cf
        a, _ = T.load()
        self.p.arm([a.poses["folded"]], 2.0)
        x, y, yaw = self.p.pose()
        own = None
        if cf.get("ok") and cf.get("xy") is not None:            # object position by the robot's own estimate
            c_, s_ = math.cos(yaw), math.sin(yaw)
            own = (x + c_ * cf["xy"][0] - s_ * cf["xy"][1], y + s_ * cf["xy"][0] + c_ * cf["xy"][1])
            self.rec["own_estimate_xy"] = [round(own[0], 3), round(own[1], 3)]
        bx, by = x + math.cos(yaw) * self.c["backoff_m"], y + math.sin(yaw) * self.c["backoff_m"]   # away: the object is behind
        self._walk([(x, y), (bx, by)], yaw, self.c["step_out_m"], self.u["speed_mps"])
        if own is None:
            self._ev("put_down_unconfirmed", cf.get("why", ""))
            return self._finish("FAILED_UNCONFIRMED", "the wrist look after the put-down does not find the object")
        if math.hypot(own[0] - W.HOME[0], own[1] - W.HOME[1]) > W.HOME_RADIUS_M:
            self._ev("put_down_unconfirmed", "outside the home zone by the robot's own estimate")
            return self._finish("FAILED_UNCONFIRMED", "object seen outside the home zone")
        self._ev("put_down_confirmed", f"{own[0]:.3f},{own[1]:.3f}")
        return self._finish("DELIVERED")

    def _grasp(self, pl) -> bool:
        wps, ig = pl["waypoints"], pl["i_grasp"]
        self.p.gripper(GRIP_OPEN)
        self.p.arm([wps[0]], 2.0)
        self.p.arm(wps[1:ig + 1], 0.4)
        self.p.gripper(GRIP_CLOSE)
        self.p.wait(1.0)
        self.p.arm(wps[ig + 1:], 0.4)
        self.p.wait(1.0)
        f = self.p.fingers()
        if self.grip_check and T.fingers_apart(f, self.cls):
            from skyfetch_core import held_check as HC
            if not HC.fingers_match(self.cls, f):           # e.g. an edge grip: never carry it, grasp again
                fs = ",".join("?" if v is None else f"{v:.4f}" for v in f)
                self._ev("grip_width_mismatch", f"fingers {fs} vs {HC.HALF_WIDTH[self.cls]:.4f}")
                self.p.gripper(GRIP_OPEN)
                self.p.wait(0.5)
                self.p.arm(list(reversed(wps[:ig])), 0.4)    # back up to the pre-grasp: the object stays where it is
                return False
        if T.fingers_apart(f, self.cls):
            self._ev("grasped", "fingers apart")
            return True
        self.p.gripper(GRIP_OPEN)
        self.p.wait(0.5)
        self.p.arm([wps[0]], 1.0)
        return False

    def _settle(self):
        """Wait (at the carry pose) until the held object stops swinging; never settled -> logged, put down anyway."""
        from skyfetch_core import settle as ST
        m = ST.SwingMeter(self._swing_ref, self.c["settle_offset_px"], self.c["settle_motion_px"], self.c["settle_window_s"])
        t0 = self.p.now()
        while True:
            t, d = self.p.swing_frame()
            m.add(t, ST.blank_centroid(d))
            if m.settled():
                break
            if t - t0 >= self.c["settle_timeout_s"]:
                break
            self.p.wait(0.1)
        ok = m.settled()
        self.rec["settle"] = {"settled": ok, "waited_s": round(self.p.now() - t0, 2), "ref": self._swing_ref,
                              "offset_px": None if m.offset() is None else round(m.offset(), 1),
                              "motion_px": None if m.motion() is None else round(m.motion(), 1), "frames": len(m.rows)}
        self._ev("settled" if ok else "settle_timeout", str(self.rec["settle"]["waited_s"]))

    def _put_down(self, pl):
        wps, ig = pl["waypoints"], pl["i_grasp"]
        self.p.arm(list(reversed(wps[ig:-1])), self.c["settle_descent_s"] if self.settle else 0.4)   # slow if settling
        self.p.wait(0.5)
        self.p.gripper(GRIP_OPEN)
        self.p.wait(1.0)
        self.p.arm(list(reversed(wps[:ig])), 0.4)               # straight up to the pre-grasp
        self._ev("put_down", "")
