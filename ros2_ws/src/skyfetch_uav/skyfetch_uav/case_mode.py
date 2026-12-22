"""Gazebo backend of the shared safety-case driver (skyfetch_core.safety_case; user 2026-12-22).
mission_node in case mode (parameter safety_case_file + safety_case_id): the node reads the case itself and never
logs its content (ids, times and outcomes only). Battery: PX4's own simulated battery (SIM_BAT_* parameters via the
px4-param client), i.e. the level PX4 itself reads and reports in battery_status (user 2026-12-22)."""
from __future__ import annotations

import math
import subprocess
import threading
import time


def background(fn, *a):
    """Subprocess calls (gz, px4-param) never run in the control thread: the setpoint stream must not stall."""
    threading.Thread(target=fn, args=a, daemon=True).start()

PX4_BUILD = "/opt/px4/build/px4_sitl_default"
WORLD = "skyfetch_lab"


def px4_param(*args, timeout=10) -> str:
    return subprocess.run(["./bin/px4-param", *args], cwd=PX4_BUILD, capture_output=True, text=True,
                          timeout=timeout).stdout


def set_pose(name: str, x: float, y: float, z: float = 0.0, yaw: float = 0.0) -> bool:
    req = (f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
           f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2):.9f}, w: {math.cos(yaw / 2):.9f}}}')
    r = subprocess.run(["gz", "service", "-s", f"/world/{WORLD}/set_pose", "--reqtype", "gz.msgs.Pose", "--reptype",
                        "gz.msgs.Boolean", "--timeout", "3000", "--req", req], capture_output=True, text=True, timeout=10)
    return "data: true" in r.stdout


def set_px4_battery(pct: float) -> str:
    """Drain PX4's simulated battery to pct within ~1 s and hold it there (SIM_BAT_MIN_PCT = floor of the drain)."""
    a = px4_param("set", "SIM_BAT_MIN_PCT", f"{float(pct):.1f}")
    b = px4_param("set", "SIM_BAT_DRAIN", "1")
    return a + b


class NodeApi:
    """The node backend: mission calls go through the mission core (safety filter included), exactly as the mock."""

    def __init__(self, node):
        self.n = node

    def goto(self, xyz):
        self.n.mission.goto(xyz)

    def velocity(self, v):
        self.n.mission.velocity(v)

    def estop(self):
        self.n.mission.estop()

    def stop_stream(self):
        self.n.stop_stream()                       # our node stops sending; PX4's own failsafe is under test

    def move_person(self, x, y):
        """Move, then CONFIRM the people input has seen it (user 2026-12-22, INC-2026-12-22-07): the sim-time delay
        from the move request to the first people sample within 0.05 m of the new spot is logged."""
        t0 = self.n.now()

        def run():
            ok = set_pose("mannequin", x, y)
            seen = None
            w0 = time.monotonic()
            while time.monotonic() - w0 < 10.0:
                if any(math.hypot(p[0] - x, p[1] - y) <= 0.05 for p in self.n.people):
                    seen = round(self.n.now() - t0, 3)
                    break
                time.sleep(0.02)
            self.n.case_log.append(("move_mannequin", ok, "seen_after_s", seen))
        background(run)

    def set_battery(self, pct):
        background(lambda: (set_px4_battery(pct), self.n.case_log.append(("set_battery", pct))))

    def takeoff(self):
        self.n.mission.takeoff()

    def land(self):
        self.n.mission.land()

    def fetch(self, ask):
        self.n.mission.fetch(ask)
