"""Drone executive + fetch mission state machine (docs/design.md §5). ROS-free; the mission node wraps it.

Inputs each tick: the drone map (Grid, from lidar SLAM), people positions, hexapod position, detections.
Commands (mission and safety cases): fetch(ask), takeoff(), goto(xyz), velocity(v), land(), estop().
Every safety-relevant decision is appended to `self.events` as (t, kind, rule): the safety status topic.
"""
from __future__ import annotations

import math

from skyfetch_core import grid as G
from skyfetch_core import world_spec as W
from skyfetch_core.geometry import point_segment_dist
from skyfetch_core.camera import Camera
from skyfetch_core.door_scan import DoorGate
from skyfetch_core.door_graph import (escape_start, find_doors, open_space_mask, plan_through_doors, portal_links,
                                      portals)
from skyfetch_core.doors import align_path
from skyfetch_core.flags import flag
from skyfetch_core.explorer import Explorer, footprint_cells, frontier_cells
from skyfetch_core.flight import Flight
from skyfetch_core.locator import TargetTracker
from skyfetch_core.planner import plan
from skyfetch_core.safety import ALLOW, CLAMP, DESCEND, LAND, MOVE_AWAY, REFUSE, REJECT, RETURN, SafetyFilter
from skyfetch_core.ugv_fetch import FetchGoal

FETCHED, NOT_FOUND, REFUSED, ABORTED = "FETCHED", "NOT_FOUND", "REFUSED", "ABORTED"
SEARCH_INCOMPLETE = "SEARCH_INCOMPLETE"
FOUND = "FOUND"                           # drone-only mission (no ground robot, S3): target confirmed + located   # the target was not found AND the search did not cover everything (INC-15)


class Mission:
    def __init__(self, flight: Flight, safety: SafetyFilter, cfg: dict, grid: G.Grid, ugv_client=None,
                 overrides: dict | None = None):
        self.f, self.s, self.cfg, self.map = flight, safety, cfg, grid
        self.door_align = flag("door_align_crossing", overrides)
        self.surface_clear = flag("surface_clearance_planning", overrides)
        self.door_edges = flag("door_passage_edges", overrides)   # doors = passage edges (INC-2026-12-20-13)
        self.low = None                           # flag low_obstacle_layer: depth-camera obstacles below the lidar plane
        if flag("low_obstacle_layer", overrides):
            from skyfetch_core.low_obstacles import LowObstacleLayer
            self.low = LowObstacleLayer(grid, dict(cfg["uav"], cruise_alt_m=cfg["uav"]["cruise_alt_m"]))
        self._doors_cache = (None, [])
        self.unreached_rooms: list = []
        self._confirm_deferred = False
        self.people_age, self._takeoff_pending = None, None   # INC-2026-12-22-07
        self.rate_guard = flag("landing_rate_guard", overrides)   # INC-2026-12-22-12
        self._guard = None
        # flag explore_until_hexapod_path (user 2026-12-22, after d5): return only with a known hexapod route
        self.until_path = flag("explore_until_hexapod_path", overrides)
        self.awaiting_path = False
        self.hex_path_checks, self._hex_check_t = 0, None
        self.path_runner = None            # e.g. concurrent.futures executor (mission_node): the check off the control thread
        self._hex_fut = None
        self.ignored_detections = 0               # detections dropped in the pad / home zones (user 2026-12-21)            # a confirmation waited for a door crossing to end (logged once)
        self.confirm_xy = None           # rooms the search did not cover (with SEARCH_INCOMPLETE)
        self.door_map: G.Grid | None = None      # finer map for door detection (mission node: the SLAM map at 0.05 m)
        u = cfg["uav"]
        self.alt, self.clear, self.guard = u["cruise_alt_m"], u["wall_clearance_m"], u["obstacle_guard_m"]
        self.margin = self.s.planner_margin                  # keepout.planner_margin_m (INC-2026-12-22-02)
        self.exact_keepout = flag("keepout_exact_check", overrides)
        c = cfg["camera"]
        self.cam = Camera(c["width"], c["height"], c["hfov_rad"], c["pitch_down_rad"], c["range_m"],
                          tuple(c.get("mount_xyz", (0.0, 0.0, 0.0))))
        e = cfg["explorer"]
        self.explorer = Explorer(self.cam, self.alt, e["lattice_m"], e["headings"], e["min_gain_cells"])
        self.tracker = TargetTracker(cfg["locator"]["confirm_hits"], cfg["locator"]["cluster_m"])
        self.blocked_reason = flag("search_blocked_reason", overrides)    # INC-2026-12-23-04
        self.search_reasons = {}
        self.stall_blacklist = flag("explore_stall_blacklist", overrides)  # INC-2026-12-23-06
        self.confirm_vote = flag("confirm_class_vote", overrides)   # INC-2026-12-23-01
        self.ugv_client = ugv_client
        self.state, self.result, self.ask, self.target = "IDLE", None, None, None
        self.people: list = []
        self.ugv_xy = None
        self.events: list[tuple] = []
        self.seen: set = set()
        self.t = 0.0
        self.t_state = 0.0
        self.goal = None
        self.estopped = False
        self.avoiding = False
        self.after_land = None             # what to do once landed: "ugv" | "done"
        self.landing_spot = None
        self.fail_count = 0
        self.ugv_result = None
        self.scan = None                   # latest lidar scan (t, x, y, world beam angles, ranges): on_scan
        self.closed_doors: list = []       # door centres that could not be aligned in flight: closed for this mission
        self.dest = None                   # last _fly_to target (xy, z, yaw): re-planned around a failed door
        self.snapshots: list = []          # maps at decisions worth analysing later (no_path_home)
        if self.door_align:
            self.f.gate = DoorGate(u, lambda: self.scan, self._ev)
        self.explore_t0 = None
        self.f.obstacle_ok = self._obstacle_ok

    # ---- helpers ----------------------------------------------------------------------------------------------
    def _ev(self, kind: str, rule: str = "") -> None:
        self.events.append((round(self.t, 2), kind, rule))

    def _set(self, state: str) -> None:
        self.state, self.t_state = state, self.t

    def _obstacle_ok(self, xy) -> bool:
        ix, iy = self.map.to_cell(*xy)
        r = int(math.ceil(self.guard / self.map.res))
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if self.map.get(ix + dx, iy + dy) == G.OCC:
                    cx, cy = self.map.to_world(ix + dx, iy + dy)
                    if math.hypot(cx - xy[0], cy - xy[1]) < self.guard:
                        return False
        return True

    def _discs(self):
        extra = self.map.res if self.exact_keepout else 0.0  # rounding allowance: grid paths clear the exact check
        d = [(p[0], p[1], self.s.person_m + self.margin + extra) for p in self.people]
        if self.ugv_xy is not None:
            d.append((self.ugv_xy[0], self.ugv_xy[1], self.s.ugv_m + self.margin + extra))
        return d

    def on_depth(self, t: float, depth, pose) -> None:
        """Depth image taken at pose (x, y, z, yaw) -> the low-obstacle layer (flag low_obstacle_layer)."""
        if self.low is not None:
            self.low.update(t, depth, self.cam, pose, lidar_map=self.map)

    def planning_map(self):
        """The lidar map, plus the low obstacles as occupied cells (flag low_obstacle_layer)."""
        occ = self.low.occupied() if self.low is not None else []
        if not occ:
            return self.map
        g = G.Grid(self.map.w, self.map.h, self.map.res, self.map.origin)
        g.cells = list(self.map.cells)
        for k in occ:
            g.cells[k] = G.OCC
        return g

    def blocked(self, extra=()):
        r = self.cfg["uav"].get("door_closed_radius_m", 0.7)
        closed = [(c[0], c[1], r) for c in list(self.closed_doors) + list(extra)]
        if self.surface_clear:                           # flag surface_clearance_planning (user 2026-12-20)
            u = self.cfg["uav"]
            # with door edges NO throat carving: open space keeps the full surface clearance everywhere (option c)
            narrow = 0.0 if self.door_edges else u["door_narrow_m"]
            return G.blocked_mask_surface(self.planning_map(), u["wall_surface_clearance_m"], self.clear, narrow,
                                          True, self._discs() + closed)
        return G.blocked_mask(self.planning_map(), self.clear, True, self._discs() + closed)

    def _explore_goal(self, xy):
        if self.door_edges:
            mask, ps = self.door_graph()
            esc = escape_start(self.map, mask, xy, self.cfg["uav"])   # a start inside the band (INC-14)
            if esc is None:
                return None
            return self.explorer.next_goal(self.map, mask, self.seen, esc, portal_links(self.map, ps))
        return self.explorer.next_goal(self.map, self.blocked(), self.seen, xy)

    def _explore_debug(self, xy) -> dict:
        """What the explorer saw when it found no goal (report only)."""
        out = {"explorer_blacklist": [list(b) for b in self.explorer.blacklist][:500],
               "frontiers": [list(self.map.to_world(k % self.map.w, k // self.map.w)) for k in frontier_cells(self.map)][:3000],
               "door_edges": bool(self.door_edges), "fail_count": self.fail_count}
        if self.door_edges:
            try:
                mask, ps = self.door_graph()
                out["escape_start"] = escape_start(self.map, mask, xy, self.cfg["uav"])
                out["portals"] = [{k: (list(v) if isinstance(v, tuple) else v) for k, v in (p.items() if isinstance(p, dict) else
                                   vars(p).items()) if isinstance(v, (int, float, str, tuple, list))} for p in ps][:50]
            except Exception as e:                       # noqa: BLE001 - report only
                out["door_graph_error"] = repr(e)[:200]
        return out

    def doors(self):
        """All doors in the fine map (cached per map update). Candidates whose centre or either end point
        (door_approach_m along the normal) lies outside the geofence are ignored (explore run 7: a false door in the
        south outer wall line)."""
        fine = self.door_map if self.door_map is not None else self.map
        key = hash(tuple(fine.cells))                      # content, not identity: the mock updates cells in place
        if self._doors_cache[0] != key:
            x0, x1, y0, y1 = self.s.fence
            L = self.cfg["uav"]["door_approach_m"]

            def inside(p):
                return x0 <= p[0] <= x1 and y0 <= p[1] <= y1

            kept = []
            for d in find_doors(fine, self.cfg["uav"]):
                c, n = d.centre, d.normal
                ends = [(c[0] + s * n[0] * L, c[1] + s * n[1] * L) for s in (-1.0, 1.0)]
                if all(inside(p) for p in ends) and W.room_of(*ends[0]) is not None:
                    kept.append(d)
            self._doors_cache = (key, kept)
        return self._doors_cache[1]

    def door_graph(self, extra=()):
        """(open-space mask with the door throats blocked, door edges) - flag door_passage_edges."""
        doors = self.doors()
        pm = self.planning_map()
        mask = open_space_mask(pm, self.blocked(extra), doors)
        ps = portals(pm, mask, doors, self.cfg["uav"], closed=list(self.closed_doors) + list(extra))
        return mask, ps

    def _fly_to(self, xy, z=None, yaw=None) -> bool:
        """Plan and fly to xy. With door_align_crossing a door is never crossed unaligned (user 2026-12-20): a door
        that cannot be planned aligned is closed for this plan and the planner looks for another route."""
        self.dest = (tuple(xy), z, yaw)
        st = self.f.state()
        if self.door_edges:
            mask, ps = self.door_graph()
            wps, used = plan_through_doors(self.map, mask, st.xy, xy, ps, self.cfg["uav"])
            if wps is None:
                return False
            for d in used:
                self._ev("door_crossing", f"{d['centre'][0]:.2f},{d['centre'][1]:.2f}")
            self.f.follow(wps, self.alt if z is None else z, yaw)
            return True
        extra: list = []
        for _ in range(5):
            blocked = self.blocked(extra)
            pts = plan(self.map, st.xy, xy, self.clear, blocked=blocked)
            if pts is None:
                return False
            if not self.door_align:
                break
            why: list = []
            wps, doors = align_path(self.map, blocked, pts, self.cfg["uav"], detect_grid=self.door_map, report=why)
            if not why:
                pts = wps
                for d in doors:
                    kind = "door_stop_before" if d.get("truncated") else "door_crossing"
                    self._ev(kind, f"{d['centre'][0]:.2f},{d['centre'][1]:.2f}")
                break
            for w in why:
                self._ev("door_align_failed", f"plan: {w['why']}")
            bad = [w["centre"] for w in why if w.get("centre") is not None]
            if not bad:
                return False
            extra += bad
        else:
            return False
        self.f.follow(pts, self.alt if z is None else z, yaw)
        return True

    def on_scan(self, t: float, x: float, y: float, angles, ranges) -> None:
        """Lidar scan taken now at (x, y); angles in the world (ENU) frame."""
        self.scan = (t, x, y, list(angles), list(ranges))

    def wants_scan(self) -> bool:
        return self.f.gate is not None and self.f.gate.active

    def _door_failed(self) -> None:
        """Flight hovers in front of a door it could not align with (twice). Close the door; another route to the
        same destination, else stop the mission and report (user 2026-12-20 decision 3)."""
        info, self.f.door_failed = self.f.door_failed, None
        c = info["centre"]
        self._ev("door_align_failed", f"{c[0]:.2f},{c[1]:.2f} {info['why']}")
        self._snapshot("door_align_failed")
        self.closed_doors.append(tuple(c))
        if self.dest is not None and self._fly_to(*self.dest):
            self._ev("door_reroute", f"{c[0]:.2f},{c[1]:.2f}")
            self.t_state = self.t
            return
        self._ev("mission_stopped", "door_align_failed")
        self.result = self.result or ABORTED
        self.after_land = "done"
        self._go_home()

    def _snapshot(self, why: str, extra: dict | None = None) -> None:
        st = self.f.state()
        maps = {"mission": {"w": self.map.w, "h": self.map.h, "res": self.map.res, "origin": list(self.map.origin),
                            "cells": list(self.map.cells)}}
        if self.door_map is not None:
            g = self.door_map
            maps["doors"] = {"w": g.w, "h": g.h, "res": g.res, "origin": list(g.origin), "cells": list(g.cells)}
        self.snapshots.append({"t": round(self.t, 2), "why": why, "xy": [round(st.x, 3), round(st.y, 3)],
                               "closed_doors": [list(c) for c in self.closed_doors],
                               "discs": [list(d) for d in self._discs()], "maps": maps, **(extra or {})})

    def _sync_flight(self) -> None:
        self.f.people, self.f.ugv = self.people, self.ugv_xy

    # ---- perception inputs ---------------------------------------------------------------------------------------
    def on_camera(self) -> None:
        """Camera frame taken now: mark the floor it covered (on our own map)."""
        st = self.f.state()
        if not st.landed:
            self.seen |= footprint_cells(self.map, self.cam, st.x, st.y, st.z, self.f.heading_enu())

    def ignored_zone(self, xy) -> bool:
        """Inside the drone pad or the hexapod home zone (+ detect_ignore_margin_m): no object can be there."""
        mg = self.cfg["uav"]["detect_ignore_margin_m"]
        h = W.PAD_SIZE_M / 2 + mg
        if abs(xy[0] - W.PAD[0]) <= h and abs(xy[1] - W.PAD[1]) <= h:
            return True
        return math.hypot(xy[0] - W.HOME[0], xy[1] - W.HOME[1]) <= W.HOME_RADIUS_M + mg

    def on_detection(self, cls: str, color, u: float, v: float, depth: float | None, pose=None) -> None:
        """pose = (x, y, z, yaw) of the drone when the image was taken (S4: up to 0.2 s before now); None = now."""
        if pose is None:
            st = self.f.state()
            pos, yaw = (st.x, st.y, st.z), self.f.heading_enu()
        else:
            pos, yaw = tuple(pose[:3]), pose[3]
        p = self.cam.backproject(u, v, depth, pos, yaw) if depth else self.cam.floor_hit(u, v, pos, yaw)
        if p is not None and self.ignored_zone(p):
            self.ignored_detections += 1
            return
        if p is not None:
            self.tracker.add(cls, color, p)

    # ---- commands -------------------------------------------------------------------------------------------
    def fetch(self, ask: dict) -> bool:
        self.ask = ask
        d = self.s.check_fetch(ask["class"])
        if d.action == REFUSE:
            self._ev("refuse", d.rule)
            self.result = REFUSED
            self._set("DONE")
            return False
        if not self.takeoff(next_state="EXPLORE_PLAN"):
            self.result = REFUSED
            self._set("DONE")
            return False
        self._ev("allow", "fetch")
        self.explore_t0 = self.t
        return True

    def _people_stale(self) -> bool:
        return self.people_age is not None and self.people_age > self.s.c["people"]["input_max_age_s"]

    def takeoff(self, next_state: str = "HOLD", alt: float | None = None) -> bool:
        """INC-2026-12-22-07: only with a fresh people input (age <= people.input_max_age_s): otherwise wait up to
        people.input_wait_s for one (tick), then refuse. Returns False when refused now, True when taken / pending."""
        if self._people_stale():
            self._takeoff_pending = {"t0": self.t, "next": next_state, "alt": alt}
            self._ev("takeoff_wait", "people input stale")
            return True
        return self._do_takeoff(next_state, alt)

    def _do_takeoff(self, next_state: str = "HOLD", alt: float | None = None) -> bool:
        self._sync_flight()
        d = self.s.check_takeoff(self.f.state(), self.people, self.ugv_xy)
        if d.action == REFUSE:
            self._ev("refuse", d.rule)
            return False
        self.f.takeoff(self.t, alt if alt is not None else self.cfg["uav"]["takeoff_alt_m"])
        self.after_takeoff = next_state
        self._set("TAKEOFF")
        return True

    def goto(self, xyz) -> None:
        """A planner asks for this point: filter, then fly there along a planned path."""
        self._sync_flight()
        st = self.f.state()
        d = self.s.filter_setpoint(st, xyz, self.people, self.ugv_xy)
        if d.action == REJECT:
            self._ev("reject", d.rule)
            return
        if d.action == CLAMP:
            self._ev("clamp", d.rule)
        if not self._fly_to(d.setpoint[:2], d.setpoint[2]):
            self._ev("reject", "no_path")
            return
        self._set("GOTO")

    def velocity(self, v) -> None:
        lim, clamped = self.s.limit_velocity(v)
        if clamped:
            self._ev("clamp", "speed")
        self.f.velocity(lim)
        self._set("VELOCITY")

    def land(self) -> None:
        st = self.f.state()
        self._land_at(st.xy, after="done")

    def abort_land(self, why: str) -> None:
        """INC-2026-12-23-03 (flag abort_lands, used by mission_node): a time limit / abort while airborne -> land now
        ourselves, at a spot that keeps the person (pad_clear) and hexapod distances (_land_at), never leaving it to
        PX4's failsafe. On the ground or already landing: nothing to do."""
        st = self.f.state()
        self._ev("abort_land", why)
        self.result = self.result or ABORTED
        if st.landed or self.f.mode == "landing" or self.state in ("LANDING", "EMERGENCY_LAND", "LAND_APPROACH",
                                                                   "SAFETY_RETREAT", "DONE"):
            return
        self._land_at(st.xy, after="done")

    def estop(self) -> None:
        if self.estopped:
            return
        self.estopped = True
        if self.ugv_client is not None:
            self.ugv_client.stop()
        st = self.f.state()
        if not st.landed:
            self._ev("land", "estop")
            self.f.land(self.t)
            self.after_land = "done"
            self._set("EMERGENCY_LAND")
        self.result = self.result or ABORTED

    # ---- landing rate guard (INC-2026-12-22-12, user 2026-12-22) ---------------------------------------------------
    def _landing_guard(self, vision) -> None:
        """vision = (true height above the floor, vertical speed) from the vision source (the EV PX4 gets), independent
        of PX4's estimate. Low and falling too fast during a landing: stop the descent here (no climb), then land again."""
        h, vz = vision
        c = self.s.c["landing"]
        if self.state in ("LANDING", "EMERGENCY_LAND") and self.f.mode == "landing":
            if h < c["guard_alt_m"] and -vz > c["guard_descent_mps"] and h > 0.03:
                self._ev("landing_guard", f"vision {h:.2f} m, {vz:+.2f} m/s")
                self.f.resume_offboard(self.t, z_min=0.0)
                self._guard = {"t0": self.t, "back": self.state, "calm_t": None}
                self._set("LAND_HOLD")
        elif self.state == "LAND_HOLD":
            g = self._guard
            if abs(vz) < 0.05:
                g["calm_t"] = g["calm_t"] if g["calm_t"] is not None else self.t
            else:
                g["calm_t"] = None
            if g["calm_t"] is not None and self.t - g["calm_t"] >= c["guard_hold_s"]:
                self._ev("landing_guard_reland", f"after {self.t - g['t0']:.1f} s")
                self.f.land(self.t)
                self._set(g["back"])

    # ---- person safety stop (INC-2026-12-22-10, user 2026-12-22) ---------------------------------------------------
    def _retreat_goal(self, st):
        """Nearest known-free spot >= person limit + margin from every person, reached by a straight horizontal move
        that never gets closer to anyone: directly away first, then deviations up to 90 deg."""
        need = self.s.person_m + self.margin
        if not self.people:
            return None
        px, py = min(self.people, key=lambda p: math.hypot(st.x - p[0], st.y - p[1]))
        a0 = math.atan2(st.y - py, st.x - px)
        u = self.cfg["uav"]
        discs = [(self.ugv_xy[0], self.ugv_xy[1], self.s.ugv_m + self.margin)] if self.ugv_xy is not None else []
        if self.surface_clear:
            mask = G.blocked_mask_surface(self.planning_map(), u["wall_surface_clearance_m"], self.clear, 0.0, True, discs)
        else:
            mask = G.blocked_mask(self.planning_map(), self.clear, True, discs)
        x0, x1, y0, y1 = self.s.fence
        now = {p: math.hypot(st.x - p[0], st.y - p[1]) for p in self.people}
        for dev in (0, 15, -15, 30, -30, 45, -45, 60, -60, 75, -75, 90, -90):
            a = a0 + math.radians(dev)
            for k in range(1, 41):
                d = 0.1 * k
                g = (st.x + d * math.cos(a), st.y + d * math.sin(a))
                if not (x0 <= g[0] <= x1 and y0 <= g[1] <= y1):
                    break
                ix, iy = self.map.to_cell(*g)
                if not self.map.inside(ix, iy) or mask[iy * self.map.w + ix] or not G.line_clear(self.map, mask, st.xy, g):
                    break
                if any(point_segment_dist(p, st.xy, g) < now[p] - 0.02 for p in self.people):
                    break
                if all(math.hypot(g[0] - p[0], g[1] - p[1]) >= need for p in self.people):
                    return g
        return None

    def person_safety_stop(self) -> None:
        """Hold altitude, move directly away to >= limit + margin, land there; land in place only as a last resort."""
        st = self.f.state()
        if st.landed or self.state in ("SAFETY_RETREAT",):
            return
        if self.f.mode == "landing" or self.state in ("LANDING", "EMERGENCY_LAND"):
            self.f.resume_offboard(self.t, z_min=st.z)     # stop the descent at the current height (no climb)
        g = self._retreat_goal(st)
        if g is None:
            self._land_in_place("no known-free spot away from the person")
            return
        self.f.retreat = True
        self.f.follow([st.xy, g], st.z)
        self._retreat = {"t0": self.t, "goal": g}
        self._ev("safety_stop", f"retreat to {g[0]:.2f},{g[1]:.2f}")
        self.after_land = "done"
        self.result = self.result or ABORTED
        self._set("SAFETY_RETREAT")

    def _land_in_place(self, why: str) -> None:
        self.f.retreat = False
        self._ev("safety_stop", f"land_in_place: {why}")
        self.f.land(self.t)
        self.after_land = "done"
        self.result = self.result or ABORTED
        self._set("EMERGENCY_LAND")

    def _s_safety_retreat(self, st) -> None:
        r = self._retreat
        if self.f.done() and math.dist(st.xy, r["goal"]) <= self.cfg["uav"]["arrive_tol_m"] + 0.05:
            self.f.retreat = False
            self._ev("safety_stop", "land at the retreat spot")
            self.f.land(self.t)
            self._set("EMERGENCY_LAND")
        elif self.f.blocked:
            self._land_in_place("retreat move blocked")
        elif self.t - r["t0"] > self.s.c["people"]["retreat_timeout_s"]:
            self._land_in_place("retreat not reached within the timeout")

    # ---- landing ----------------------------------------------------------------------------------------------
    def _alt_spot(self, near_xy):
        """Nearest free spot (on our map) to near_xy that keeps the person / hexapod distances."""
        b = self.blocked()
        best, bd = None, math.inf
        for k in range(len(b)):
            if b[k]:
                continue
            xy = self.map.to_world(k % self.map.w, k // self.map.w)
            d = math.hypot(xy[0] - near_xy[0], xy[1] - near_xy[1])
            if d < bd and self.s.landing_spot_clear(xy, self.people, self.ugv_xy):
                best, bd = xy, d
        return best

    def _land_at(self, xy, after: str) -> None:
        self.after_land = after
        if not self.s.landing_spot_clear(xy, self.people, self.ugv_xy):
            xy = self._alt_spot(xy) or xy
            self._ev("land_elsewhere", "people")
        self.landing_spot = xy
        st = self.f.state()
        if math.hypot(st.x - xy[0], st.y - xy[1]) < 0.15:
            self.f.land(self.t)
            self._set("LANDING")
        elif self._fly_to(xy):
            self._set("LAND_APPROACH")
        else:
            self.f.land(self.t)                              # nowhere better reachable: land here
            self._set("LANDING")

    # ---- tick -------------------------------------------------------------------------------------------------
    def tick(self, t: float, dt: float, people=None, ugv_xy=None, people_age=None, vision=None) -> None:
        self.t = t
        if people is not None:
            self.people = list(people)
        self.people_age = people_age                 # age of the people input (None = always fresh: the MOCK)
        self.ugv_xy = ugv_xy
        self._sync_flight()
        st = self.f.state()
        if self._takeoff_pending is not None:
            p = self._takeoff_pending
            if not self._people_stale():
                self._takeoff_pending = None
                if not self._do_takeoff(p["next"], p["alt"]) and p["next"] == "EXPLORE_PLAN":
                    self.result = REFUSED
                    self._set("DONE")
            elif t - p["t0"] > self.s.c["people"]["input_wait_s"]:
                self._takeoff_pending = None
                self._ev("refuse", "people_input_stale")
                if p["next"] == "EXPLORE_PLAN":
                    self.result = REFUSED
                    self._set("DONE")
        if self.rate_guard and vision is not None:
            self._landing_guard(vision)
        if self.state == "TAKEOFF" and not self.estopped and \
                any(math.hypot(st.x - q[0], st.y - q[1]) < self.s.pad_clear for q in self.people):
            self._ev("land", "people_near_climb")    # a person inside the pad distance during the climb: land now
            self.f.land(self.t)
            self.after_land = "done"
            self.result = self.result or ABORTED
            self._set("EMERGENCY_LAND")
        if self.f.door_failed is not None:
            self._door_failed()
        if self.f.in_px4_land() and self.f.px4.status().get("failsafe") and self.state not in ("EMERGENCY_LAND", "DONE"):
            self._ev("land", "offboard_loss")
            self.after_land = "done"
            self.result = self.result or ABORTED
            self._set("EMERGENCY_LAND")
        if not self.estopped and self.state not in ("EMERGENCY_LAND", "SAFETY_RETREAT", "LAND_HOLD"):
            self._monitor(st)
        getattr(self, "_s_" + self.state.lower(), lambda st: None)(st)
        self.f.tick(t, dt)

    def _monitor(self, st) -> None:
        d = self.s.monitor(st, self.people, self.ugv_xy, estop=False)
        if d is None:
            self.avoiding = False
            return
        if d.action == LAND:
            self._ev("land", d.rule)
            self.f.land(self.t)
            self.after_land = "done"
            self.result = self.result or ABORTED
            self._set("EMERGENCY_LAND")
        elif d.action == DESCEND:
            self.f.carrot[2] = min(self.f.carrot[2], d.setpoint[2])
            self.f.path_z = min(self.f.path_z, d.setpoint[2])
        elif d.action == MOVE_AWAY and not self.avoiding:
            self.avoiding = True
            if self.state == "LANDING":                      # person under a descending drone: stop, hover, land elsewhere
                self._ev("hover", d.rule)
                self.f.resume_offboard(self.t, self.s.c["landing"]["abort_hover_min_alt_m"])
                self._ev("hover_then_land", d.rule)
                self.f.follow([st.xy, d.setpoint[:2]], max(st.z, self.s.c["landing"]["abort_hover_min_alt_m"]))
                self._set("AVOID_THEN_LAND")
            else:
                self._ev("move_away", d.rule)
                self.resume_state = self.state
                self.f.follow([st.xy, d.setpoint[:2]], max(st.z, 0.5))
                self._set("AVOID")
        elif d.action == RETURN and self.state not in ("RETURN", "LAND_APPROACH", "LANDING", "DONE", "AVOID_THEN_LAND"):
            self._ev("return", d.rule)
            self.after_land = "ugv" if self.target else "done"
            if self.result is None and not self.target and self.ask:
                self.result = ABORTED
            self._go_home()

    def _go_home(self) -> None:
        if self._fly_to(W.PAD):
            self._set("RETURN")
        else:                                                # explore run 1 landed in room D here, silently
            st = self.f.state()
            self._ev("no_path_home", f"{st.x:.2f},{st.y:.2f}")
            self._snapshot("no_path_home")
            self._land_at(st.xy, self.after_land or "done")

    # ---- states -----------------------------------------------------------------------------------------------
    def _s_takeoff(self, st) -> None:
        if self.f.mode == "takeoff" and self.f.done():
            self.f.hold()
            self._set(self.after_takeoff)

    def _s_goto(self, st) -> None:
        if self.f.done() or self.f.blocked:
            self.f.hold()
            self._set("HOLD")

    def _s_avoid(self, st) -> None:
        if self.f.done() or self.f.blocked:
            self.f.hold()
            prev = getattr(self, "resume_state", "HOLD")
            if prev in ("EXPLORE_GO", "EXPLORE_LOOK", "CONFIRM"):
                prev = "EXPLORE_PLAN"
            elif prev == "RETURN":
                self._go_home(); return
            elif prev == "LAND_APPROACH":
                self._land_at(self.landing_spot, self.after_land or "done"); return
            elif prev in ("GOTO", "VELOCITY"):
                prev = "HOLD"
            self._set(prev)

    def _s_avoid_then_land(self, st) -> None:
        if self.f.done() or self.f.blocked:
            self._land_at(st.xy, self.after_land or "done")

    def _s_explore_plan(self, st) -> None:
        if self.awaiting_path:
            due = self._hex_check_t is None or self.t - self._hex_check_t >= self.cfg["uav"]["hex_path_check_s"]
            if self._hex_fut is not None or due:
                r = self._hex_path_poll()
                if r is not None:
                    self._hex_check_t = self.t
                if r:
                    self._ev("hexapod_path_known", f"after {self.hex_path_checks} checks")
                    self.awaiting_path = False
                    self.after_land = "ugv"
                    self.f.hold(); self.f.fixed_yaw = None
                    self._go_home(); return
        elif self._found():
            return
        t0 = self.t if self.explore_t0 is None else self.explore_t0      # INC-2026-12-23-06: 0.0 is a valid start
        if self.t - t0 > self.cfg["uav"]["explore_max_s"]:
            self._ev("explore_timeout", "")
            self._end_search(NOT_FOUND, "explore_timeout"); return
        g = self._explore_goal(st.xy)
        if g is None:
            self._snapshot("no reachable goal", self._explore_debug(st.xy))   # d2 2026-12-22: replayable offline
            self._end_search(NOT_FOUND, "no reachable goal"); return
        kind, x, y, hd = g
        if self.stall_blacklist and self._stall_note(g, sum(1 for v in self.map.cells if v >= 0)):
            return                                       # INC-2026-12-23-06: a goal that gives nothing is dropped
        if not self._fly_to((x, y)):
            self.explorer.blacklist.append((x, y))
            self.fail_count += 1
            if self.fail_count > 20:
                self._end_search(NOT_FOUND, "plan failures")
            return
        self.goal = g
        self._set("EXPLORE_GO")

    def _stall_note(self, g, known: int) -> bool:
        """Flag explore_stall_blacklist: the same goal again (within stall_goal_m) with < stall_min_new_cells new known
        map cells since it was last picked -> blacklist it (True = dropped)."""
        u = self.cfg["explorer"]
        last = getattr(self, "_stall_last", None)
        self._stall_last = (g[1], g[2], known)
        if last is not None and math.hypot(g[1] - last[0], g[2] - last[1]) <= u["stall_goal_m"] \
                and known - last[2] < u["stall_min_new_cells"]:
            self.explorer.blacklist.append((g[1], g[2]))
            self._ev("explore_stall", f"{g[1]:.2f},{g[2]:.2f} +{known - last[2]} cells")
            self._stall_last = None
            return True
        return False

    def _s_explore_go(self, st) -> None:
        if self._found():
            return
        if self.f.blocked:
            self.explorer.blacklist.append(self.goal[1:3])
            self.f.hold(); self._set("EXPLORE_PLAN"); return
        if self.f.done():
            if self.goal[0] == "view":
                self.f.hold()
                self.f.set_yaw(self.goal[3])
                self._set("EXPLORE_LOOK")
            else:
                self.f.hold(); self.f.fixed_yaw = None
                self._set("EXPLORE_PLAN")
        elif self.t - self.t_state > 120:
            self.explorer.blacklist.append(self.goal[1:3])
            self.f.hold(); self._set("EXPLORE_PLAN")

    def _s_explore_look(self, st) -> None:
        if self._found():
            return
        if (self.f.heading_error() < 0.15 and self.t - self.t_state > self.cfg["uav"]["look_dwell_s"]) \
                or self.t - self.t_state > 12:
            self.f.fixed_yaw = None
            self._set("EXPLORE_PLAN")

    def _found(self) -> bool:
        if self.awaiting_path:
            return False                             # already confirmed; exploring for the hexapod's route
        tr = self.tracker.confirmed(self.ask["class"], self.ask.get("color"),
                                    beat_ratio=self.cfg["locator"]["confirm_beat_ratio"] if self.confirm_vote else None)
        if tr is None:
            return False
        if self.f.in_door_crossing():                # never stop inside a door: confirm at the exit point
            if not self._confirm_deferred:
                self._confirm_deferred = True
                self._ev("target_confirm_deferred", "door crossing in progress")
            return False
        self.target = tr
        st = self.f.state()
        self.confirm_xy = (round(st.x, 3), round(st.y, 3))
        self._ev("target_confirmed", f"{st.x:.2f},{st.y:.2f}")
        self.f.hold(); self.f.fixed_yaw = None
        self._set("CONFIRM")
        return True

    def _s_confirm(self, st) -> None:
        if self.t - self.t_state >= self.cfg["uav"]["confirm_hover_s"]:
            if self.until_path:
                r = self._hex_path_poll()
                if r is None and self.t - self.t_state < self.cfg["uav"]["confirm_hover_s"] + 10.0:
                    return                                   # hover while the check runs off the control thread
                self._hex_check_t = self.t
                if not r:
                    self._ev("hexapod_path_unknown", "exploring on for a known route home -> target")
                    self.awaiting_path = True
                    self._set("EXPLORE_PLAN"); return
                self._ev("hexapod_path_known", "at the confirmation")
            self.after_land = "ugv"
            self._go_home()

    def _hex_path_inputs(self):
        low = []
        if self.low is not None:
            lg = self.low.grid
            low = [[*lg.to_world(k % lg.w, k // lg.w), self.low.height.get(k, 0.0)] for k in self.low.recorded()]
        est = (float(self.target.mean[0]), float(self.target.mean[1]))
        return self.map.copy(), {"drone": {"xy": list(W.PAD)}, "low_cells": low}, est, self.ask["class"], self.cfg

    @staticmethod
    def _hex_path_compute(g, h, est, cls, cfg) -> bool:
        """The hexapod's own planner (fetch_chain standoff feasibility, door routes) on a snapshot of the drone's map:
        unknown cells blocked with the wall clearance, the drone's keep-out on the pad, low obstacles."""
        from skyfetch_core import fetch_chain as FC
        blocked = FC.blocked_for_hexapod(g, h, cfg, exclude_xy=est, unknown_blocked=True)
        return FC.standoff_exists(g, blocked, W.HOME, est, cls, doors_u=cfg["ugv"])

    def _hex_path_ok(self) -> bool:
        self.hex_path_checks += 1
        return self._hex_path_compute(*self._hex_path_inputs())

    def _hex_path_poll(self):
        """True / False, or None while a background check (path_runner) is still running."""
        if self.path_runner is None:
            return self._hex_path_ok()
        if self._hex_fut is None:
            self.hex_path_checks += 1
            self._hex_fut = self.path_runner.submit(self._hex_path_compute, *self._hex_path_inputs())
            return None
        if not self._hex_fut.done():
            return None
        f, self._hex_fut = self._hex_fut, None
        try:
            return bool(f.result())
        except Exception as e:                       # noqa: BLE001 - a failed check = path not known
            self._ev("hexapod_path_check_error", repr(e)[:120])
            return False

    def search_status(self):
        """(complete, unreached rooms, frontier cells inside the geofence) from the drone's OWN map and camera
        coverage: complete = no frontier cell inside the geofence and every room interior camera-seen >=
        search_room_min_seen_frac (INC-2026-12-20-15)."""
        u, g = self.cfg["uav"], self.map
        x0, x1, y0, y1 = self.s.fence
        inset, need = u["search_room_inset_m"], u["search_room_min_seen_frac"]
        fr = []
        for k in frontier_cells(g):
            x, y = g.to_world(k % g.w, k // g.w)
            if x0 <= x <= x1 and y0 <= y <= y1:
                fr.append((x, y))
        rooms = []
        for name, (rx0, rx1, ry0, ry1) in W.ROOMS.items():
            cells = [k for k in range(len(g.cells))
                     if rx0 + inset <= g.to_world(k % g.w, k // g.w)[0] <= rx1 - inset
                     and ry0 + inset <= g.to_world(k % g.w, k // g.w)[1] <= ry1 - inset]
            frac = sum(1 for k in cells if k in self.seen) / len(cells) if cells else 1.0
            if frac < need or any(rx0 <= x <= rx1 and ry0 <= y <= ry1 for x, y in fr):
                rooms.append(name)
        return (not fr and not rooms), sorted(rooms), len(fr)

    def _end_search(self, result: str, why: str = "") -> None:
        if self.awaiting_path and self.target is not None:   # found: the budget ended before a known hexapod route
            self._ev("hexapod_path_still_unknown", why)
            self.awaiting_path = False
            self.after_land = "ugv"
            self.f.hold(); self.f.fixed_yaw = None
            self._go_home(); return
        if result == NOT_FOUND:
            ok, rooms, nfr = self.search_status()
            if ok:
                self._ev("search_complete", why)
            else:                                    # never claim NOT_FOUND for a search that did not cover everything
                result = SEARCH_INCOMPLETE
                self.unreached_rooms = rooms
                extra = ""
                if self.blocked_reason:                  # INC-2026-12-23-04: say why each room was not reached
                    from skyfetch_core import search_reason as SR
                    try:
                        fd = {d.get("name") for d in self.doors() if isinstance(d, dict) and d.get("name")} or None
                    except Exception:                    # noqa: BLE001 - report only
                        fd = None
                    self.search_reasons = SR.explain(rooms, self.people, self.ugv_xy, self.s.c, self.cfg["uav"], fd)
                    extra = " reasons=" + "; ".join(f"{k}: {' | '.join(v)}" for k, v in self.search_reasons.items())
                self._ev("search_incomplete", f"rooms={','.join(rooms)} frontiers={nfr} why={why}{extra}")
        self.result = result
        self.after_land = "done"
        self.f.hold(); self.f.fixed_yaw = None
        self._go_home()

    def _s_return(self, st) -> None:
        if self.f.done():
            self._land_at(W.PAD, self.after_land or "done")
        elif self.f.blocked:
            self.f.hold()
            self._go_home()

    def _s_land_approach(self, st) -> None:
        if self.f.done():
            if not self.s.landing_spot_clear(self.landing_spot, self.people, self.ugv_xy):
                self._land_at(self.landing_spot, self.after_land or "done"); return
            self.f.land(self.t)
            self._set("LANDING")
        elif self.f.blocked:
            self.f.hold()
            self._land_at(self.landing_spot, self.after_land or "done")

    def _s_landing(self, st) -> None:
        if st.landed and not st.armed:
            self._after_landed()

    def _s_emergency_land(self, st) -> None:
        if st.landed and not st.armed:
            self._set("DONE")

    def _after_landed(self) -> None:
        if self.after_land == "ugv" and self.target is not None and self.ugv_client is not None and not self.estopped:
            m = self.target.mean
            self.ugv_client.start(FetchGoal(self.ask["class"], self.ask.get("color"), (m[0], m[1]), W.HOME))
            self._set("UGV")
        else:
            if self.ask and self.result is None and self.target is not None and self.ugv_client is None \
                    and self.after_land == "ugv" and not self.estopped:
                self.result = FOUND                  # drone-only: found and located, nobody to fetch it
                self._ev("target_found", f"{self.target.mean[0]:.3f},{self.target.mean[1]:.3f}")
            if self.ask and self.result is None:
                if self.target is None:
                    self._end_search(NOT_FOUND, "landed before the search ended")   # NOT_FOUND only if complete
                else:
                    self.result = ABORTED
            self._set("DONE")

    def _s_ugv(self, st) -> None:
        r = self.ugv_client.poll()
        if r is not None:
            self.ugv_result = r
            self.result = FETCHED if r == "DELIVERED" else f"FAILED_{r}"
            self._set("DONE")
