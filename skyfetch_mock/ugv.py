"""Kinematic hexapod port for the fetch machine (MOCK: no legs, no physics, no real grasp)."""
from __future__ import annotations

import math

from skyfetch_core import grid as G
from skyfetch_core.planner import plan

DURATIONS = {"approach": 20.0, "align": 10.0, "search": 30.0, "grasp": 15.0, "verify": 5.0, "fold": 5.0, "place": 10.0}
HEIGHT = {"can": 0.06, "small_box": 0.025, "mini_cone": 0.05, "mini_extinguisher": 0.05, "mini_toolbox": 0.04}


class MockUgv:
    def __init__(self, xy, objects: list[dict], cfg: dict, map_fn, people_fn, grasp_failures: int = 0):
        self.x, self.y = xy
        self.objects, self.cfg, self.map_fn, self.people_fn = objects, cfg["ugv"], map_fn, people_fn
        self.grasp_failures = grasp_failures
        self.carrying = None
        self.action, self.t_left, self.result, self.info = None, 0.0, ("ok", {}), {}
        self.path, self.speed = [], 0.0
        self.picked: list[int] = []

    @property
    def xy(self):
        return (self.x, self.y)

    def _match(self, xy, radius, cls, color):
        best, bd = None, radius
        for i, o in enumerate(self.objects):
            if i == self.carrying or o["class"] != cls or (color and o.get("color") != color):
                continue
            d = math.hypot(o["x"] - xy[0], o["y"] - xy[1])
            if d <= bd:
                best, bd = i, d
        return best

    def start(self, action: str, **kw) -> None:
        self.action, self.kw, self.result, self.info = action, kw, None, {}
        if action == "stand":
            self.path, self.result = [], ("ok", {})
            return
        if action == "navigate":
            g = self.map_fn()
            discs = [(p[0], p[1], self.cfg["person_keepout_m"]) for p in self.people_fn()]
            pts = plan(g, self.xy, kw["xy"], self.cfg["clearance_m"], discs, unknown_blocked=True, snap_m=0.8) \
                or plan(g, self.xy, kw["xy"], self.cfg["clearance_m"], discs, unknown_blocked=False, snap_m=0.8)
            if pts is None:
                self.result = ("fail", {"reason": "no path"})
                return
            self.path = self._cut(pts, kw.get("standoff", 0.0), kw["xy"])
            self.speed = kw["speed"]
            return
        self.t_left = DURATIONS[action]

    @staticmethod
    def _cut(pts, standoff, goal):
        if standoff <= 0:
            return pts[1:]
        out = []
        for p in pts[1:]:
            if math.hypot(p[0] - goal[0], p[1] - goal[1]) <= standoff:
                prev = out[-1] if out else pts[0]
                d = math.hypot(goal[0] - prev[0], goal[1] - prev[1])
                if d > standoff:
                    k = (d - standoff) / d
                    out.append((prev[0] + (goal[0] - prev[0]) * k, prev[1] + (goal[1] - prev[1]) * k))
                break
            out.append(p)
        return out

    def poll(self):
        return self.result if self.result is not None else ("running", {})

    def step(self, dt: float) -> None:
        if self.result is not None or self.action is None:
            return
        if self.action == "navigate":
            step = self.speed * dt
            while self.path and step > 0:
                tx, ty = self.path[0]
                d = math.hypot(tx - self.x, ty - self.y)
                if d <= step:
                    self.x, self.y = tx, ty
                    step -= d
                    self.path.pop(0)
                else:
                    self.x += (tx - self.x) / d * step
                    self.y += (ty - self.y) / d * step
                    step = 0
            self._carry()
            if not self.path:
                self.result = ("ok", {})
            return
        self.t_left -= dt
        if self.t_left > 0:
            return
        kw, a = self.kw, self.action
        if a == "approach":
            self.result = ("ok", {})
        elif a == "align":
            i = self._match(kw["xy"], self.cfg["align_tol_m"], self.goal_cls, self.goal_color)
            self.result = ("ok", {}) if i is not None else ("fail", {})
        elif a == "search":
            i = self._match(kw["xy"], kw["radius"], self.goal_cls, self.goal_color)
            self.result = ("ok", {"xy": (self.objects[i]["x"], self.objects[i]["y"])}) if i is not None else ("fail", {})
        elif a == "grasp":
            i = self._match(self.kw_target(), self.cfg["align_tol_m"] + 0.05, self.goal_cls, self.goal_color)
            if i is None or self.grasp_failures > 0:
                self.grasp_failures = max(0, self.grasp_failures - 1)
                self.result = ("fail", {})
            else:
                self.carrying = i
                self.picked.append(i)
                self.result = ("ok", {})
        elif a == "verify":
            self.result = ("ok", {}) if self.carrying is not None else ("fail", {})
        elif a == "fold":
            self.result = ("ok", {})
        elif a == "place":
            if self.carrying is not None:
                o = self.objects[self.carrying]
                o["x"], o["y"] = kw["xy"]
                self.carrying = None
                self.result = ("ok", {})
            else:
                self.result = ("fail", {"dropped": True})

    def kw_target(self):
        return self.goal_xy

    def _carry(self) -> None:
        if self.carrying is not None:
            o = self.objects[self.carrying]
            o["x"], o["y"] = self.x, self.y


class UgvClient:
    """In-process stand-in for the FetchObject action client (ROS action later)."""

    def __init__(self, machine, port: MockUgv):
        self.m, self.port = machine, port

    def start(self, goal) -> None:
        self.port.goal_cls, self.port.goal_color, self.port.goal_xy = goal.cls, goal.color, goal.target_xy
        self.m.start(goal)

    def poll(self):
        self.port.goal_xy = self.m.goal.target_xy
        return self.m.tick()

    def stop(self) -> None:
        self.m.stop()
