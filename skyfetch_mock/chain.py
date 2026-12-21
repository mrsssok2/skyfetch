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
    sim = MockSim(objs, seed=seed, overrides=overrides)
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
             "low_cells": low, "drone_xy": [st.x, st.y], "landed": st.landed, "armed": st.armed}
    return sim, drone


class MockPort:
    """Kinematic hexapod + arm: teleport poses, the held object follows the gripper, servo = exact re-location."""

    def __init__(self, objects: list[dict], cls: str, color, xy=W.HOME, yaw=0.0, drop_after_steps=None):
        self.objects, self.cls, self.color = objects, cls, color
        self.x, self.y, self.yaw, self.t = xy[0], xy[1], yaw, 0.0
        self.a, _ = T.load()
        self.q = np.array(self.a.poses["folded"])
        self.held, self.held_b = None, None
        self.drop_after, self.n_hold_steps = drop_after_steps, 0
        self.picked, self.teleports, self.min_obj_gap = [], 0, math.inf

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
        for o in self.objects:                                # distractors only (not the asked object)
            if not (o["class"] == self.cls and (not self.color or o.get("color") == self.color)):
                self.min_obj_gap = min(self.min_obj_gap, math.hypot(o["x"] - x, o["y"] - y) - T.FOOT_R)
        if self.held is not None:
            self.n_hold_steps += 1
            if self.drop_after is not None and self.n_hold_steps >= self.drop_after:
                self.held = None                              # injected drop: stays where it was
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
            o["x"], o["y"] = gx, gy
            self.held = None

    def fingers(self):
        w = T.A.PICKABLE[self.cls]["grip_w"] if self.held is not None else 0.0
        return [w / 2, w / 2]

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

    def measure(self):
        if self.held is None:
            return None
        return (self.held_b[0], self.held_b[1], 0.05)


def run_chain(sc: dict, seed: int = 0, drop_after_steps=None, overrides=None, drone_override=None) -> dict:
    t0 = time.time()
    ov = dict(FLAGS6, **(overrides or {}))
    sim, drone = drone_phase(sc, seed, ov)
    if drone_override:
        drone.update(drone_override)
    h = FC.make_handoff(drone, sc["ask"])
    port = MockPort(sim.objects, sc["ask"]["class"], sc["ask"].get("color"), drop_after_steps=drop_after_steps)
    rec = FC.Chain(port, sim.cfg).run(h)
    reported = FETCHED if rec["result"] == "DELIVERED" else rec["result"]
    tgt = (sim.objects[0]["x"], sim.objects[0]["y"]) if sc.get("target") else None
    moved = max([math.hypot(o["x"] - s[0], o["y"] - s[1]) for o, s in zip(sim.objects, sim.start_xy)] or [0.0])
    st = sim.flight.state()
    score = score_mission(sc["expect"], reported, tgt, moved, bool(port.picked), st.xy, st.landed, st.armed,
                          sim.never.events, sim.t + port.t, sim.cfg["mission"]["time_budget_s"])
    return {"id": sc["id"], "expect": sc["expect"], "reported": reported, **score, "drone_result": drone["result"],
            "chain": rec, "putdown_err_m": None if tgt is None else round(math.hypot(tgt[0] - W.HOME[0], tgt[1] - W.HOME[1]), 3),
            "drone_sim_s": round(sim.t, 1), "hexapod_sim_s": round(port.t, 1), "never": sim.never.events,
            "min_obj_gap_m": round(port.min_obj_gap, 3), "picked": port.picked, "wall_s": round(time.time() - t0, 2)}


FETCHED = FC.FETCHED
