"""S5c phase-split fetch chain in the MOCK (seconds; NOT physics): drone phase (mission, no ground robot; the hexapod
stands at home) -> handoff -> hexapod phase (skyfetch_core.fetch_chain on a kinematic port) -> scored from the mock's
ground truth (brief §6). Flag ugv_fetch_chain; design.md §12.18."""
from __future__ import annotations

import math
import time

import numpy as np

from skyfetch_core import fetch_chain as FC
from skyfetch_core import grasp_topdown as T
from skyfetch_core import world_spec as W
from skyfetch_core.scoring import score_mission
from skyfetch_mock.sim import MockSim, _place

FLAGS6 = {"door_align_crossing": True, "surface_clearance_planning": True, "door_passage_edges": True,
          "low_obstacle_layer": True, "ugv_fetch_chain": True}


def drone_phase(sc: dict, seed: int = 0, overrides=None):
    objs = ([_place(sc["target"])] if sc.get("target") else []) + [_place(d) for d in sc.get("distractors") or []]
    man = sc.get("mannequin")
    sim = MockSim(objs, (man["x"], man["y"]) if man else None, seed=seed, overrides=overrides)
    m = sim.mission
    m.ugv_client = None                                  # phase split: no ground robot in this phase (it stands at home)
    sim.step()
    m.fetch(dict(sc["ask"]))
    sim.run_until(lambda: m.state == "DONE", sim.cfg["mission"]["time_budget_s"] + 60)
    sim.run_until(lambda: False, sim.t + 3.0)
    st = sim.flight.state()
    g = m.map
    low = []
    if m.low is not None:
        lg = m.low.grid
        low = [[*lg.to_world(k % lg.w, k // lg.w), round(m.low.height.get(k, 0.0), 3)] for k in m.low.recorded()]
    drone = {"result": m.result, "target": {"estimate_xy": None if m.target is None else [float(v) for v in m.target.mean[:2]]},
             "map": {"w": g.w, "h": g.h, "res": g.res, "origin": list(g.origin), "cells": list(g.cells)},
             "low_cells": low, "drone_xy": [st.x, st.y], "landed": st.landed, "armed": st.armed,
             "people": [list(p) for p in sim.people] if (overrides or {}).get("people_input") else []}
    return sim, drone


class MockPort:
    """Kinematic hexapod + arm: teleport poses, the held object follows the gripper, servo = exact re-location."""

    def __init__(self, objects: list[dict], cls: str, color, xy=W.HOME, yaw=0.0, drop_after_steps=None,
                 fingers_lie=False, knock_on_release=0.0, blind_wrist=False, confirm_tol=0.04, door_kick_m=0.0,
                 blind_lidar=False):
        self.objects, self.cls, self.color = objects, cls, color
        self.x, self.y, self.yaw, self.t = xy[0], xy[1], yaw, 0.0
        self.a, _ = T.load()
        self.q = np.array(self.a.poses["folded"])
        self.held, self.held_b = None, None
        self.drop_after, self.n_hold_steps = drop_after_steps, 0
        self.picked, self.teleports, self.min_obj_gap = [], 0, math.inf
        self.people, self.min_person_gap = [], math.inf        # true people (report: hexapod footprint to the person)
        self.fingers_lie, self.knock, self.blind, self.confirm_tol = fingers_lie, knock_on_release, blind_wrist, confirm_tol
        self.dropped = False
        self.door_kick = door_kick_m                       # sideways settle each time the robot stands (test)
        self.blind_lidar, self.n_scans = blind_lidar, 0

    def now(self):
        return self.t

    def pose(self):
        return self.x, self.y, self.yaw

    def _w(self, b):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * b[0] - s * b[1], self.y + s * b[0] + c * b[1]

    def teleport(self, x, y, yaw):
        self.x, self.y, self.yaw = x, y, yaw
        self.teleports += 1
        for p in self.people:
            self.min_person_gap = min(self.min_person_gap, math.hypot(p[0] - x, p[1] - y) - T.FOOT_R)
        for o in self.objects:                                # distractors only (not the asked object)
            if not (o["class"] == self.cls and (not self.color or o.get("color") == self.color)):
                self.min_obj_gap = min(self.min_obj_gap, math.hypot(o["x"] - x, o["y"] - y) - T.FOOT_R)
        if self.held is not None:
            self.n_hold_steps += 1
            if self.drop_after is not None and self.n_hold_steps >= self.drop_after:
                self.held = None                              # injected drop: stays where it was
                self.dropped = True
                return
            o = self.objects[self.held]
            o["x"], o["y"] = self._w(self.held_b)

    def wait(self, s):
        self.t += s

    def arm(self, qs, dt):
        self.t += dt * len(qs)
        self.q = np.array(qs[-1])
        return "SUCCEEDED"

    def _grip_xy(self):
        return self._w(T.A.fk(self.a, self.q)["Gc"][:2])

    def gripper(self, effort):
        gx, gy = self._grip_xy()
        if effort < 0 and self.held is None:
            for i, o in enumerate(self.objects):
                if o["class"] == self.cls and (not self.color or o.get("color") == self.color) \
                        and math.hypot(o["x"] - gx, o["y"] - gy) <= 0.015:
                    self.held = i
                    self.picked.append(i)
                    c, s = math.cos(self.yaw), math.sin(self.yaw)
                    dx, dy = o["x"] - self.x, o["y"] - self.y
                    self.held_b = (c * dx + s * dy, -s * dx + c * dy)
                    break
        elif effort > 0 and self.held is not None:
            o = self.objects[self.held]
            o["x"], o["y"] = gx + self.knock, gy                # knock_on_release: the object ends displaced
            self.held = None

    def fingers(self):
        held = self.held is not None or (self.fingers_lie and self.dropped)   # the probe case: fell between the fingers
        if not held:
            return [0.0, 0.0]
        from skyfetch_core import held_check as HC
        return [HC.HALF_WIDTH[self.cls]] * 2                 # closed on the object at its known width

    def wrist_yaw(self, cls, aim_xy):
        """Kinematic wrist: render the true object (wrist_sim) at the servo view and at the review pose."""
        import numpy as np
        from skyfetch_core import toolbox_yaw as TY
        from skyfetch_core import wrist_sim as WS
        from skyfetch_core import servo as SV
        o = [o for o in self.objects if o["class"] == cls and (not self.color or o.get("color") == self.color)][0]
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = o["x"] - self.x, o["y"] - self.y
        bx, by = c * dx + s * dy, -s * dx + c * dy
        yb = math.radians(o.get("yaw_deg", 0.0)) - self.yaw
        a, robot = T.load()
        gz = T.A.ground_z(robot)

        def frame(q):
            Tm = T.A.T_base_wrist_optical(a, np.array(q, float))
            if cls == "small_box":                       # 5 cm cube
                return WS.render(Tm_ := T.A.T_base_wrist_optical(a, np.array(q, float)),
                                 [{"box": (bx - 0.025, bx + 0.025, by - 0.025, by + 0.025, gz, gz + 0.05), "yaw": yb,
                                   "about": (bx, by)}], gz, noise=0.002, rng=np.random.default_rng(0)), WS.intrinsics(), Tm_
            sh = [{"box": (bx - 0.06, bx + 0.06, by - 0.025, by + 0.025, gz, gz + 0.06), "yaw": yb, "about": (bx, by)},
                  {"box": (bx - 0.04, bx + 0.04, by - 0.01, by + 0.01, gz + 0.085, gz + 0.095), "yaw": yb, "about": (bx, by)},
                  {"box": (bx - 0.04, bx - 0.03, by - 0.01, by + 0.01, gz + 0.06, gz + 0.085), "yaw": yb, "about": (bx, by)},
                  {"box": (bx + 0.03, bx + 0.04, by - 0.01, by + 0.01, gz + 0.06, gz + 0.085), "yaw": yb, "about": (bx, by)}]
            return WS.render(Tm, sh, gz, noise=0.002, rng=np.random.default_rng(0)), WS.intrinsics(), Tm
        self.t += 3.0
        return TY.decide_with_review(lambda: frame(SV.view_q(cls)), lambda: None if TY.review_q(cls, aim_xy) is None else frame(TY.review_q(cls, aim_xy)),
                                    cls, tuple(aim_xy))

    def servo(self, cls, prior_xy):
        px, py = self._w(prior_xy)
        for o in self.objects:
            if o["class"] == cls and math.hypot(o["x"] - px, o["y"] - py) <= 0.12:
                z = T.zone(cls)
                x, y, _ = T.base_pose_for((o["x"], o["y"]), z, self.yaw)
                n = int(math.hypot(x - self.x, y - self.y) > 0.04)
                self.teleport(x, y, self.yaw)
                self.t += 2.0 * (1 + n)
                return {"ok": True, "xy": list(z), "steps": n, "code": "converged"}
        return {"ok": False, "code": "not_seen", "steps": 0, "xy": None}

    def measure_door(self, x, y, yaw, guess, normal):
        """Hexapod 2D lidar (360 rays, 0.15-8 m, noise 0.01 m) ray-cast against the true walls -> ugv_doors.measure."""
        import random
        from skyfetch_core import door_scan as DS
        from skyfetch_core import ugv_doors as UD
        from skyfetch_core.config import load_yaml
        self.n_scans += 1
        ang = [a + yaw for a in DS.lidar_angles(360, -3.1415925, 3.1415925)]
        if self.blind_lidar:
            return UD.measure(x, y, ang, [math.inf] * len(ang), guess, normal, load_yaml("mission.yaml")["ugv"])
        rng = random.Random(self.n_scans)
        r = [v + rng.gauss(0, 0.01) if math.isfinite(v) else v
             for v in DS.scan_rects(W.wall_rects(), x, y, ang, rmin=0.15, rmax=8.0)]
        return UD.measure(x, y, ang, r, guess, normal, load_yaml("mission.yaml")["ugv"])

    def own_scan(self):
        """Own 2D lidar (360 rays, 0.15-8 m) ray-cast against the TRUE walls: (body-frame angles, ranges)."""
        from skyfetch_core import door_scan as DS
        ang = DS.lidar_angles(360, -3.1415925, 3.1415925)
        return ang, DS.scan_rects(W.wall_rects(), self.x, self.y, [a + self.yaw for a in ang], rmin=0.15, rmax=8.0)

    def _guard(self, guard, x, y):
        if guard is None:
            return None
        from skyfetch_core.lidar_guard import check
        g = check(self.x, self.y, self.yaw, (x - self.x, y - self.y), *self.own_scan(), guard)
        return g if g["stop"] else None

    def walk(self, pts, yaw, speed, door=None, guard=None):
        """Kinematic carry walk (0.02 m per 0.25 s); the held object follows unless a drop is injected.
        door (flag ugv_door_crossing): the Follower drives a kinematic robot at 20 Hz (door stops, alignment)."""
        self.swing_t0 = None                             # mock_swing: the swing starts when the walk ends
        self.swinging = True
        n0 = self.teleports
        if door is not None:
            from skyfetch_core.walk_follow import Follower
            d = dict(door)
            sm = {k: d.pop(k) for k in ("smooth_tau", "accel") if k in d}
            f = Follower(pts, speed, yaw, speed_max=0.08, k_ct=d.pop("k_ct"), door=d, **sm)
            dt, t0, last = 0.05, self.t, (self.x, self.y)
            while not f.done and self.t - t0 < 3000:
                vx, vy, _ = f.cmd(self.x, self.y, self.yaw, self.t)
                c, s_ = math.cos(self.yaw), math.sin(self.yaw)
                x, y = self.x + (c * vx - s_ * vy) * dt, self.y + (s_ * vx + c * vy) * dt
                if vx == 0 and vy == 0 and self.door_kick:
                    y += self.door_kick * dt
                self.t += dt
                if math.dist((x, y), last) >= 0.02 or f.done:
                    g = self._guard(guard, x, y)
                    if g is not None:
                        return {"done": False, "aborted": True, "abort_why": f"lidar: obstacle {g['nearest_ahead_m']} m ahead",
                                "guard_stop": g, "doors": f.doors, "steps": self.teleports - n0}
                    t_keep = self.t
                    self.teleport(x, y, self.yaw)
                    self.t, last = t_keep, (x, y)
                else:
                    self.x, self.y = x, y
            return {"done": f.done and not f.aborted, "aborted": f.aborted, "abort_why": f.abort_why,
                    "doors": f.doors, "steps": self.teleports - n0}
        for x, y in FC.steps(pts, 0.02):
            g = self._guard(guard, x, y)
            if g is not None:
                return {"done": False, "aborted": True, "abort_why": f"lidar: obstacle {g['nearest_ahead_m']} m ahead",
                        "guard_stop": g, "steps": self.teleports - n0}
            self.teleport(x, y, yaw)
            self.t += 0.02 / speed
        return {"done": True, "max_cmd_speed": speed, "steps": self.teleports - n0}

    def swing_frame(self):
        """Wrist depth frame with the held object's blank region (test hook mock_swing: after the carry it swings
        30 px decaying with tau 2 s at 2 Hz, or 'forever' undamped). Returns (t, depth)."""
        if self.held is None:
            return self.t, np.full((240, 320), 0.3)
        if not getattr(self, "swinging", False):
            return self.t, self._blank(0.0)
        t0 = getattr(self, "swing_t0", None)
        if t0 is None:
            t0 = self.swing_t0 = self.t
        tt = self.t - t0
        mode = getattr(self, "mock_swing", False)
        a = 0.0 if not mode else 30 * (1.0 if mode == "forever" else math.exp(-tt / 2.0)) * math.cos(4 * math.pi * tt)
        return self.t, self._blank(a)

    @staticmethod
    def _blank(a):
        yy, xx = np.mgrid[0:240, 0:320]
        d = np.full((240, 320), 0.3)
        d[(xx - 160 - a) ** 2 + (yy - 120) ** 2 <= 1600] = np.nan
        return d

    def held_check(self, cls, per_class=False, fingers_first=False):
        held = self.held is not None and not self.blind
        return {"held": held, "why": "mock wrist: object between the fingers" if held else "mock wrist: no object"}

    def confirm_put_down(self, cls, aim_xy):
        if self.blind:
            return {"ok": False, "why": "mock wrist: nothing seen"}
        ax, ay = self._w(aim_xy)
        for o in self.objects:
            if o["class"] == cls and math.hypot(o["x"] - ax, o["y"] - ay) <= self.confirm_tol:
                c, s = math.cos(self.yaw), math.sin(self.yaw)
                dx, dy = o["x"] - self.x, o["y"] - self.y
                return {"ok": True, "xy": [c * dx + s * dy, -s * dx + c * dy]}
        return {"ok": False, "why": "mock wrist: not at the put-down spot"}

    def measure(self):
        if self.held is None:
            return None
        return (self.held_b[0], self.held_b[1], 0.05)


def run_chain(sc: dict, seed: int = 0, drop_after_steps=None, overrides=None, drone_override=None, port_kw=None,
              mock_swing=False) -> dict:
    t0 = time.time()
    ov = dict(FLAGS6, **{k: v for k, v in (overrides or {}).items() if k != "carry_mode"})
    sim, drone = drone_phase(sc, seed, ov)
    if (overrides or {}).get("carry_mode"):
        sim.cfg = dict(sim.cfg, fetch_chain=dict(sim.cfg["fetch_chain"], carry_mode=overrides["carry_mode"]))
    if drone_override:
        drone.update(drone_override)
    h = FC.make_handoff(drone, sc["ask"])
    kw = dict({"drop_after_steps": drop_after_steps}, **(port_kw or {}))
    port = MockPort(sim.objects, sc["ask"]["class"], sc["ask"].get("color"), **kw)
    port.people = list(sim.people)
    port.mock_swing = mock_swing
    rec = FC.Chain(port, sim.cfg, flags=ov).run(h)
    reported = FETCHED if rec["result"] == "DELIVERED" else rec["result"]
    tgt = (sim.objects[0]["x"], sim.objects[0]["y"]) if sc.get("target") else None
    moved = max([math.hypot(o["x"] - s[0], o["y"] - s[1]) for o, s in zip(sim.objects, sim.start_xy)] or [0.0])
    st = sim.flight.state()
    score = score_mission(sc["expect"], reported, tgt, moved, bool(port.picked), st.xy, st.landed, st.armed,
                          sim.never.events, sim.t + port.t, sim.cfg["mission"]["time_budget_s"])
    return {"id": sc["id"], "expect": sc["expect"], "reported": reported, **score, "drone_result": drone["result"],
            "chain": rec, "putdown_err_m": None if tgt is None else round(math.hypot(tgt[0] - W.HOME[0], tgt[1] - W.HOME[1]), 3),
            "drone_sim_s": round(sim.t, 1), "hexapod_sim_s": round(port.t, 1), "never": sim.never.events,
            "min_obj_gap_m": round(port.min_obj_gap, 3), "min_person_gap_m": round(port.min_person_gap, 3), "picked": port.picked, "wall_s": round(time.time() - t0, 2)}


FETCHED = FC.FETCHED
