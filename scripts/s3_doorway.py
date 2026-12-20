#!/usr/bin/env python3
"""S3 step 1 + 2 (INSIDE the container): EV axis check, then the doorway position-hold check (user 2026-12-20).

Route on fixed waypoints at 1.0 m (centrelines through the door centres; this check is about holding, not planning):
  take off at the pad (1, 1) -> +1 m x (2, 1) hold 5 s -> +1 m y (2, 2) hold 5 s      [axis check: PX4 vs ground truth]
  -> door A-B (4, 2) -> B-C (6, 4) -> C-D (4, 6) -> D-A (2, 4): approach 0.8 m before the door on its centreline,
     hold 30 s at the door centre, leave 0.8 m past it -> back to the pad -> PX4 land -> auto-disarm.
Per door, from ground truth while inside the door zone (±0.6 m across the wall): max lateral deviation from the
centreline (during the hold and over the whole passage), min clearance prop tip -> wall (2D, 0.38 m radius).
"Too tight" (fixed before the run): max lateral deviation > 0.07 m or any contact. Contacts are counted by the run
script from /skyfetch_lab/wall_contacts.

usage: python3 scripts/s3_doorway.py OUT.json [--hold 30] [--timeout 900]
"""
import argparse
import json
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter

from skyfetch_core import world_spec as W
from skyfetch_core.config import load_yaml, safety as load_safety
from skyfetch_core.flight import Flight
from skyfetch_core.px4_mock import CMD_NAV_LAND
from skyfetch_core.safety import SafetyFilter
from skyfetch_uav.px4_ros import Px4Ros

ALT, TOO_TIGHT_M = 1.0, 0.07


def door_legs():
    legs = []
    for name in ("A-B", "B-C", "C-D", "D-A"):
        axis, c, lo, hi = W.DOORS[name]
        m = (lo + hi) / 2
        legs.append((name, axis, c, m))
    return legs


# fixed route: (label, waypoint list, hold_s, door name or None)
def route(hold):
    r = [("axis_x", [(2.0, 1.0)], 5.0, None), ("axis_y", [(2.0, 2.0)], 5.0, None)]
    prev_exit = None
    corners = {"A-B": [(3.2, 2.0)], "B-C": [(6.0, 2.0), (6.0, 3.2)], "C-D": [(6.0, 6.0), (4.8, 6.0)],
               "D-A": [(2.0, 6.0), (2.0, 4.8)]}
    exits = {"A-B": (4.8, 2.0), "B-C": (6.0, 4.8), "C-D": (3.2, 6.0), "D-A": (2.0, 3.2)}
    for name, axis, c, m in door_legs():
        centre = (c, m) if axis == "x" else (m, c)
        r.append((f"door_{name}", corners[name] + [centre], hold, name))
        r.append((f"exit_{name}", [exits[name]], 0.0, None))
    r.append(("home", [(1.0, 2.0), W.PAD], 3.0, None))
    return r


class Doorway(Node):
    def __init__(self, a):
        super().__init__("s3_doorway", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.a = a
        self.cfg = load_yaml("mission.yaml")
        self.dt = 1.0 / self.cfg["uav"]["setpoint_rate_hz"]
        self.px4 = Px4Ros(self, "uav")
        self.create_subscription(Odometry, "/uav/gt_odom", self.on_gt, 20)
        self.gt = None
        self.flight = None
        self.legs = route(a.hold)
        self.leg, self.phase, self.t_phase = -1, "connect", 0.0
        self.res = {"axis": {}, "doors": {}, "phases": [], "reasons": []}
        self.track = []
        self.done = False
        self.wall0 = time.time()
        self.create_timer(self.dt, self.tick)

    def on_gt(self, m):
        p = m.pose.pose.position
        self.gt = (p.x, p.y, p.z)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_phase(self, p, t):
        self.phase, self.t_phase = p, t
        self.res["phases"].append((p, round(t, 2), round(time.time() - self.wall0, 1)))
        self.get_logger().info(f"phase {p}")

    def record(self, t, st):
        gx, gy, gz = self.gt
        label = self.legs[self.leg][0] if 0 <= self.leg < len(self.legs) else self.phase
        self.track.append((round(t, 2), label, self.phase, round(gx, 4), round(gy, 4), round(gz, 4),
                           round(st.x, 4), round(st.y, 4), round(st.z, 4)))

    def next_leg(self, t):
        self.leg += 1
        if self.leg >= len(self.legs):
            self.flight.land(t)
            self.set_phase("land", t)
            return
        label, pts, hold, door = self.legs[self.leg]
        st = self.flight.state()
        self.flight.follow([st.xy] + list(pts), ALT)
        self.set_phase(f"go:{label}", t)

    def tick(self):
        t = self.now()
        if time.time() - self.wall0 > self.a.timeout:
            self.res["reasons"].append(f"timeout in {self.phase}")
            self.done = True
            return
        if self.phase == "connect":
            if self.px4.connect() and self.px4.ready() and self.gt is not None:
                self.flight = Flight(self.px4, SafetyFilter(load_safety()), self.cfg)
                st = self.flight.state()
                self.res["start_px4_enu"] = [round(v, 3) for v in (st.x, st.y, st.z)]
                self.res["start_gt"] = [round(v, 3) for v in self.gt]
                self.flight.takeoff(t, ALT)
                self.set_phase("takeoff", t)
            return
        f = self.flight
        st = f.state()
        if self.gt is not None:
            self.record(t, st)
        if self.phase == "takeoff":
            if f.mode == "takeoff" and f.done():
                f.hold()
                self.next_leg(t)
        elif self.phase.startswith("go:"):
            if f.blocked:
                self.res["reasons"].append(f"blocked on {self.phase} (events {f.events[-3:]})")
                f.hold()
                f.land(t)
                self.set_phase("land", t)
            elif f.done():
                f.hold()
                self.set_phase("hold:" + self.legs[self.leg][0], t)
        elif self.phase.startswith("hold:"):
            if t - self.t_phase >= self.legs[self.leg][2]:
                self.next_leg(t)
        elif self.phase == "land":
            s = self.px4.status()
            if s["nav_state"] != "AUTO_LAND" and s["armed"] and not s["landed"]:
                self.px4.vehicle_command(t, CMD_NAV_LAND)
            if s["landed"] and not s["armed"]:
                self.set_phase("disarmed", t)
                self.done = True
            return
        f.tick(t, self.dt)


def analyse(r, track):
    # axis check: mean over each 5 s hold, PX4 local (ENU) vs ground truth
    for lab in ("axis_x", "axis_y"):
        rows = [x for x in track if x[2] == f"hold:{lab}"]
        if rows:
            n = len(rows)
            gt = [sum(x[3 + i] for x in rows) / n for i in range(3)]
            px = [sum(x[6 + i] for x in rows) / n for i in range(3)]
            r["axis"][lab] = {"gt": [round(v, 3) for v in gt], "px4": [round(v, 3) for v in px],
                              "err_m": round(math.dist(gt, px), 3), "n": n}
    ax, ay = r["axis"].get("axis_x"), r["axis"].get("axis_y")
    s = r.get("start_gt")
    if ax and ay and s:
        r["axis_signs_ok"] = (ax["gt"][0] - s[0] > 0.8 and ay["gt"][1] - ax["gt"][1] > 0.8
                              and ax["px4"][0] - r["start_px4_enu"][0] > 0.8 and ay["px4"][1] - ax["px4"][1] > 0.8)
        if not r["axis_signs_ok"] or max(ax["err_m"], ay["err_m"]) > 0.05:
            r["reasons"].append("axis check: PX4 vs ground truth > 0.05 m or wrong sign")
    for name, axis, c, m in door_legs():
        zx0, zx1, zy0, zy1 = W.door_zone(name)            # ±0.6 m across the wall AND the door span ±0.2 m

        def inside(x):
            return zx0 <= x[3] <= zx1 and zy0 <= x[4] <= zy1 and x[5] > 0.3
        lat = (lambda x: abs(x[4] - m)) if axis == "x" else (lambda x: abs(x[3] - m))
        zone = [x for x in track if inside(x)]
        hold = [x for x in track if x[2] == f"hold:door_{name}"]
        if not zone:
            r["doors"][name] = {"reached": False}
            r["reasons"].append(f"door {name} not reached")
            continue
        d = {"reached": True, "zone_samples": len(zone), "hold_samples": len(hold),
             "max_lateral_m": round(max(map(lat, zone)), 3),
             "max_lateral_hold_m": round(max(map(lat, hold)), 3) if hold else None,
             "min_prop_clearance_m": round(min(W.dist_to_walls(x[3], x[4]) for x in zone) - W.UAV_RADIUS_M, 3),
             "hold_z_range": [min(x[5] for x in hold), max(x[5] for x in hold)] if hold else None}
        d["too_tight"] = d["max_lateral_m"] > TOO_TIGHT_M
        r["doors"][name] = d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--hold", type=float, default=30.0)
    ap.add_argument("--timeout", type=float, default=900.0)
    a = ap.parse_args()
    rclpy.init()
    n = Doorway(a)
    try:
        while rclpy.ok() and not n.done:
            rclpy.spin_once(n, timeout_sec=0.05)
    finally:
        r = n.res
        analyse(r, n.track)
        if n.gt is not None:
            r["final_gt"] = [round(v, 3) for v in n.gt]
            r["landing_err_m"] = round(math.hypot(n.gt[0] - W.PAD[0], n.gt[1] - W.PAD[1]), 3)
        r["landed_disarmed"] = any(p[0] == "disarmed" for p in r["phases"])
        r["wall_s"] = round(time.time() - n.wall0, 1)
        r["track"] = n.track
        with open(a.out, "w") as fh:
            json.dump(r, fh, indent=1)
        print(json.dumps({"doors": r["doors"], "axis": r["axis"], "axis_signs_ok": r.get("axis_signs_ok"),
                          "landed_disarmed": r["landed_disarmed"], "landing_err_m": r.get("landing_err_m"),
                          "reasons": r["reasons"], "wall_s": r["wall_s"]}))
        n.destroy_node()
        rclpy.shutdown()
    ok = r["landed_disarmed"] and not r["reasons"] and not any(d.get("too_tight") for d in r["doors"].values())
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
