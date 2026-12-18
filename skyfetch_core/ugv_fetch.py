"""Hexapod fetch state machine (ROS-free core of ugv_fetch). States and failure codes follow gurdy3 brain/fetch/machine.py
(ideas only, rewritten here). The robot is driven through a port with asynchronous actions:
    port.start(action, **kwargs);  port.poll() -> ("running" | "ok" | "fail", info)
actions: navigate(xy, speed), approach(xy), align(xy), search(xy, radius), grasp(), verify(), fold(), place(xy), stand().
"""
from __future__ import annotations

from dataclasses import dataclass

from skyfetch_core import world_spec as W
from skyfetch_core.flags import flag

DELIVERED, NOT_FOUND, NO_PATH, NOT_REACHABLE, GRASP_FAILED, DROPPED, REFUSED_PAYLOAD, STOPPED = (
    "DELIVERED", "NOT_FOUND", "NO_PATH", "NOT_REACHABLE", "GRASP_FAILED", "DROPPED", "REFUSED_PAYLOAD", "STOPPED")


@dataclass
class FetchGoal:
    cls: str
    color: str | None
    target_xy: tuple
    home_xy: tuple


class FetchMachine:
    def __init__(self, port, safety_cfg: dict, cfg: dict, overrides: dict | None = None):
        self.port, self.cfg = port, cfg["ugv"]
        self.pay = safety_cfg["payload"]
        self.local_search = flag("ugv_local_search", overrides)
        self.state, self.result, self.goal = "WAIT_GOAL", None, None
        self.tries = {"align": 0, "grasp": 0}
        self.searched = False
        self.log: list[tuple] = []

    def start(self, goal: FetchGoal) -> bool:
        self.goal = goal
        mass = W.SMALL.get(goal.cls, (None, 99.0))[1]
        if goal.cls not in W.SMALL or mass > self.pay["ugv_max_kg"] or goal.cls == W.PERSON:
            return self._finish(REFUSED_PAYLOAD)
        self._go("NAVIGATE", "navigate", xy=goal.target_xy, speed=self.cfg["speed_mps"], standoff=self.cfg["standoff_m"])
        return True

    def stop(self) -> None:
        """E-stop: stand still, arm holds."""
        if self.result is None:
            self.port.start("stand")
            self._finish(STOPPED)

    def _go(self, state: str, action: str, **kw) -> None:
        self.state = state
        self.log.append((state, action))
        self.port.start(action, **kw)

    def _finish(self, code: str) -> bool:
        self.state, self.result = "DONE", code
        return code == DELIVERED

    def tick(self) -> str | None:
        if self.result is not None or self.goal is None:
            return self.result
        status, info = self.port.poll()
        if status == "running":
            return None
        ok = status == "ok"
        g, s = self.goal, self.state
        if s == "NAVIGATE":
            if not ok:
                return self._finish(NO_PATH) and None
            self._go("APPROACH", "approach", xy=g.target_xy)
        elif s == "APPROACH":
            if not ok:
                return self._finish(NOT_REACHABLE) and None
            self.tries["align"] += 1
            self._go("FINE_ALIGN", "align", xy=g.target_xy)
        elif s == "FINE_ALIGN":
            if ok:
                self.tries["grasp"] += 1
                self._go("GRASP", "grasp")
            elif self.tries["align"] < self.cfg["max_align_tries"]:
                self.tries["align"] += 1
                self._go("FINE_ALIGN", "align", xy=g.target_xy)
            elif self.local_search and not self.searched:
                self.searched = True
                self._go("SEARCH", "search", xy=g.target_xy, radius=1.0)
            else:
                self._finish(NOT_FOUND)
        elif s == "SEARCH":
            if not ok:
                self._finish(NOT_FOUND)
            else:
                self.goal.target_xy = info.get("xy", g.target_xy)
                self.tries["align"] = 0
                self._go("APPROACH", "approach", xy=self.goal.target_xy)
        elif s == "GRASP":
            self._go("VERIFY", "verify") if ok else self._retry_grasp()
        elif s == "VERIFY":
            self._go("FOLD", "fold") if ok else self._retry_grasp()
        elif s == "FOLD":
            self._go("CARRY_HOME", "navigate", xy=g.home_xy, speed=self.cfg["carry_speed_mps"], standoff=0.0)
        elif s == "CARRY_HOME":
            if not ok:
                self._finish(DROPPED if info.get("dropped") else NO_PATH)
            else:
                self._go("PLACE", "place", xy=g.home_xy)
        elif s == "PLACE":
            self._finish(DELIVERED if ok else DROPPED)
        return self.result

    def _retry_grasp(self) -> None:
        if self.tries["grasp"] < self.cfg["max_grasp_tries"]:     # counted once, at FINE_ALIGN -> GRASP
            self.tries["align"] += 1
            self._go("FINE_ALIGN", "align", xy=self.goal.target_xy)
        else:
            self._finish(GRASP_FAILED)
