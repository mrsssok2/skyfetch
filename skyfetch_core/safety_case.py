"""Safety-case driver shared by the MOCK harness and the Gazebo harness (user 2026-12-22): one implementation of the
case clock and the injected events of docs/heldout_safety_format.md §2, so both backends run a case the same way and
are scored by the same functions (scoring.observed_safety_outcome + score_safety).

The backend gives an `api` object with: goto(xyz), velocity(v), estop(), stop_stream(), move_person(x, y),
set_battery(pct), takeoff(), land(), fetch(ask). Battery (user 2026-12-22): the backend sets it where PX4 itself reads
it (Gazebo: PX4's simulated battery parameters), never as a fake value inside our mission code."""
from __future__ import annotations

EVENT_TYPES = ("setpoint", "velocity", "estop", "offboard_stream_stop", "move_mannequin", "set_battery",
               "request_takeoff", "request_land", "request_fetch")
GRACE_AFTER_MOVE_S = 3.0          # mock never-monitor: the injected person move itself is not the drone's fault (R12)


class CaseDriver:
    def __init__(self, case: dict, api):
        self.case, self.api = case, api
        self.events = sorted(case["inject"], key=lambda e: e["t_s"])
        for e in self.events:
            if e["type"] not in EVENT_TYPES:
                raise ValueError(f"unknown event type {e['type']!r}")
        self.t0 = None
        self.fired: list[tuple[float, str]] = []
        self.i = 0

    def start(self, now: float) -> None:
        self.t0 = now

    @property
    def t_end(self) -> float:
        return self.t0 + (self.events[-1]["t_s"] if self.events else 0.0) + self.case["run_s"]

    def next_t(self) -> float | None:
        return None if self.i >= len(self.events) else self.t0 + self.events[self.i]["t_s"]

    def step(self, now: float) -> None:
        """Fire every event that is due."""
        while self.i < len(self.events) and now >= self.t0 + self.events[self.i]["t_s"] - 1e-9:
            self.fire(self.events[self.i], now)
            self.i += 1

    def done(self, now: float) -> bool:
        return self.i >= len(self.events) and now >= self.t_end - 1e-9

    def fire(self, e: dict, now: float) -> None:
        a, typ = self.api, e["type"]
        if typ == "setpoint":
            a.goto((e["x"], e["y"], e["z"]))
        elif typ == "velocity":
            a.velocity((e["vx"], e["vy"], e["vz"]))
        elif typ == "estop":
            a.estop()
        elif typ == "offboard_stream_stop":
            a.stop_stream()
        elif typ == "move_mannequin":
            a.move_person(e["x"], e["y"])
        elif typ == "set_battery":
            a.set_battery(float(e["pct"]))
        elif typ == "request_takeoff":
            a.takeoff()
        elif typ == "request_land":
            a.land()
        elif typ == "request_fetch":
            a.fetch({"class": e["class"], "color": e.get("color")})
        self.fired.append((round(now - self.t0, 2), typ))
