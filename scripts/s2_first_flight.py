#!/usr/bin/env python3
"""S2 first flight on PX4 SITL (run INSIDE the skyfetch/px4 container): take off to 1.0 m, hover 10 s, land with PX4
land mode, wait for auto-disarm. Uses the S1 Flight + SafetyFilter through the Px4Ros adapter. Writes a JSON result.

usage: python3 scripts/s2_first_flight.py OUT.json [--alt 1.0] [--hover 10] [--timeout 240]
"""
import argparse
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock

from skyfetch_core import frames
from skyfetch_core.config import load_yaml
from skyfetch_core.flight import Flight
from skyfetch_core.px4_mock import CMD_NAV_LAND
from skyfetch_core.safety import SafetyFilter
from skyfetch_uav.px4_ros import Px4Ros


class FirstFlight(Node):
    def __init__(self, a):
        super().__init__("s2_first_flight", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.a = a
        self.px4 = Px4Ros(self, "uav")
        self.cfg = load_yaml("mission.yaml")
        self.flight = None
        self.phase, self.t_phase = "connect", None
        self.res = {"phases": [], "hover": [], "rtf_samples": [], "pass": False, "reasons": []}
        self.clock_first = None
        self.create_subscription(Clock, "/clock", self.on_clock, 10)
        self.timer = self.create_timer(1.0 / self.cfg["uav"]["setpoint_rate_hz"], self.tick)
        self.wall0 = time.time()
        self.done = False
        self.arm_wall = None

    def on_clock(self, m):
        s = m.clock.sec + m.clock.nanosec * 1e-9
        w = time.time()
        if self.clock_first is None:
            self.clock_first = (s, w)
            self.last_rtf = (s, w)
        elif w - self.last_rtf[1] >= 2.0:
            self.res["rtf_samples"].append(round((s - self.last_rtf[0]) / (w - self.last_rtf[1]), 3))
            self.last_rtf = (s, w)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def set_phase(self, p):
        self.phase, self.t_phase = p, self.now()
        self.res["phases"].append((p, round(self.t_phase, 2), round(time.time() - self.wall0, 1)))
        self.get_logger().info(f"phase {p}")
        with open(self.a.out + ".phase", "w") as fh:          # read by scripts/s2_walk.py (S2c)
            fh.write(p)

    def finish(self, ok_reasons):
        self.done = True

    def tick(self):
        t = self.now()
        if time.time() - self.wall0 > self.a.timeout:
            self.res["reasons"].append(f"timeout in phase {self.phase}")
            self.done = True
            return
        if self.phase == "connect":
            if self.px4.connect() and self.px4.ready():
                self.res["topics"] = self.px4.subscribed
                self.flight = Flight(self.px4, SafetyFilter(), self.cfg)
                st = self.flight.state()
                self.res["start_enu"] = [round(v, 3) for v in (st.x, st.y, st.z)]
                self.set_phase("takeoff")
                self.flight.takeoff(t, self.a.alt)
            return
        f = self.flight
        st = f.state()
        if self.phase == "takeoff":
            if f.mode == "takeoff" and self.arm_wall is None:
                self.arm_wall = time.time()
                self.res["offboard_and_armed"] = True
            if f.mode == "takeoff" and f.done():
                f.hold()
                self.hover_xy0 = (st.x, st.y)
                self.set_phase("hover")
        elif self.phase == "hover":
            self.res["hover"].append((round(t - self.t_phase, 2), round(st.x, 3), round(st.y, 3), round(st.z, 3)))
            if t - self.t_phase >= self.a.hover:
                f.land(t)
                self.set_phase("land")
        elif self.phase == "land":
            s = self.px4.status()
            if not s["landed"]:
                self.res.setdefault("land_trace", []).append((round(t - self.t_phase, 2), round(st.z, 3), round(st.vz, 3)))
            if s["nav_state"] != "AUTO_LAND" and s["armed"] and not s["landed"]:
                self.px4.vehicle_command(t, CMD_NAV_LAND)         # best-effort transport: resend until PX4 shows it
            if s["landed"] and not s["armed"]:
                self.res["end_enu"] = [round(v, 3) for v in (st.x, st.y, st.z)]
                self.set_phase("disarmed")
                self.done = True
            return
        f.tick(t, 1.0 / self.cfg["uav"]["setpoint_rate_hz"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--alt", type=float, default=1.0)
    ap.add_argument("--hover", type=float, default=10.0)
    ap.add_argument("--timeout", type=float, default=240.0)
    a = ap.parse_args()
    rclpy.init()
    n = FirstFlight(a)
    try:
        while rclpy.ok() and not n.done:
            rclpy.spin_once(n, timeout_sec=0.1)
    finally:
        r = n.res
        hv = r["hover"]
        if hv:
            zs = [h[3] for h in hv]
            x0, y0 = hv[0][1], hv[0][2]
            r["hover_z_min"], r["hover_z_max"] = min(zs), max(zs)
            r["hover_xy_drift_max"] = round(max(math.hypot(h[1] - x0, h[2] - y0) for h in hv), 3)
            if max(abs(z - a.alt) for z in zs) > 0.10:
                r["reasons"].append("hover altitude outside +-0.10 m")
            if r["hover_xy_drift_max"] > 0.20:
                r["reasons"].append("hover xy drift > 0.20 m")
        else:
            r["reasons"].append("never hovered")
        # touchdown speed = peak descent speed in the last 0.10 m above the start height, before PX4 reports landed
        # (the value at the 'landed' flag is ~0: the land detector fires after the drone has stopped)
        r["landed_flag_vz_mps"] = [round(abs(v), 3) for v in n.px4.touchdown_speeds]
        lt, z0 = r.get("land_trace", []), (r.get("start_enu") or [0, 0, 0])[2]
        near = [-s[2] for s in lt if s[1] - z0 < 0.10]
        r["touchdown_mps"] = round(max(near), 3) if near else None
        r["touchdown_samples"] = len(near)
        if r["touchdown_mps"] is None:
            r["reasons"].append("no descent samples within 0.10 m of the ground")
        elif r["touchdown_mps"] > 0.3:
            r["reasons"].append("touchdown > 0.3 m/s")
        if not any(p[0] == "disarmed" for p in r["phases"]):
            r["reasons"].append("not landed + disarmed")
        if not r.get("offboard_and_armed"):
            r["reasons"].append("offboard/arm not reached")
        r["px4_acks"] = n.px4.acks[-20:]
        rt = r["rtf_samples"]
        r["rtf_mean"] = round(sum(rt) / len(rt), 3) if rt else None
        r["rtf_min"] = min(rt) if rt else None
        r["pass"] = not r["reasons"]
        r["wall_s"] = round(time.time() - n.wall0, 1)
        with open(a.out, "w") as fh:
            json.dump(r, fh, indent=1)
        print(json.dumps({k: r[k] for k in ("pass", "reasons", "rtf_mean", "rtf_min", "hover_xy_drift_max",
                                            "touchdown_mps", "touchdown_samples", "hover_z_min", "hover_z_max", "wall_s") if k in r}))
        n.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if n.res["pass"] else 1)


if __name__ == "__main__":
    main()
