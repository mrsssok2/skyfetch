#!/usr/bin/env python3
"""S2c walking measurement (INSIDE the container): wait until the drone hovers (FLIGHT_JSON.phase == 'hover'), measure
RTF 10 s sim standing, then /cmd_vel 0.10 m/s forward for 30 s sim, then 0 for 5 s. Ground-truth odometry of the
hexapod gives distance, speed, tilt and falls (fall = body z < 0.06 m or |roll| / |pitch| > 45 deg). Writes JSON.

usage: python3 scripts/s2_walk.py OUT.json FLIGHT_JSON [--v 0.10] [--walk 30] [--stand 10]
"""
import argparse
import json
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

FALL_Z, FALL_TILT = 0.06, math.radians(45)


def rpy(q):
    sinr = 2 * (q.w * q.x + q.y * q.z)
    cosr = 1 - 2 * (q.x * q.x + q.y * q.y)
    sinp = max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))
    return math.atan2(sinr, cosr), math.asin(sinp)


class Walk(Node):
    def __init__(self, a):
        super().__init__("s2_walk", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.a = a
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/odom/ground_truth", self.on_odom, 50)
        self.create_subscription(Clock, "/clock", self.on_clock, 50)
        self.create_subscription(String, "/policy/status", self.on_status, 10)
        self.odom = None
        self.track = []                       # (phase, t_sim, x, y, z, roll, pitch)
        self.clock = []                       # (t_sim, t_wall)
        self.status = {}
        self.phase, self.t0 = "wait_hover", None
        self.done = False
        self.create_timer(0.05, self.tick)    # 20 Hz on sim time
        self.wall0 = time.time()

    def on_clock(self, m):
        self.clock.append((m.clock.sec + m.clock.nanosec * 1e-9, time.time(), self.phase))

    def on_status(self, m):
        self.status[m.data] = self.status.get(m.data, 0) + 1

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        r, pi = rpy(q)
        self.odom = (p.x, p.y, p.z, r, pi)
        if self.phase in ("stand", "walk", "stop"):
            self.track.append((self.phase, round(self.now(), 3), round(p.x, 4), round(p.y, 4), round(p.z, 4),
                               round(r, 4), round(pi, 4)))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self):
        t = self.now()
        if time.time() - self.wall0 > self.a.timeout:
            self.done = True
            return
        cmd = Twist()
        if self.phase == "wait_hover":
            try:
                ph = open(self.a.flight + ".phase").read().strip()
            except OSError:
                ph = ""
            if ph == "hover" and self.odom is not None:
                self.phase, self.t0 = "stand", t
        elif self.phase == "stand" and t - self.t0 >= self.a.stand:
            self.phase, self.t0 = "walk", t
        elif self.phase == "walk":
            cmd.linear.x = self.a.v
            if t - self.t0 >= self.a.walk:
                self.phase, self.t0 = "stop", t
        elif self.phase == "stop" and t - self.t0 >= 5.0:
            self.done = True
        self.pub.publish(cmd)


def rtf(clock, phase):
    c = [x for x in clock if x[2] == phase]
    out, last = [], None
    for s, w, _ in c:
        if last is None:
            last = (s, w)
        elif w - last[1] >= 2.0:
            out.append(round((s - last[0]) / (w - last[1]), 3))
            last = (s, w)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("flight")
    ap.add_argument("--v", type=float, default=0.10)
    ap.add_argument("--walk", type=float, default=30.0)
    ap.add_argument("--stand", type=float, default=10.0)
    ap.add_argument("--timeout", type=float, default=380.0)
    a = ap.parse_args()
    rclpy.init()
    n = Walk(a)
    try:
        while rclpy.ok() and not n.done:
            rclpy.spin_once(n, timeout_sec=0.05)
    finally:
        r = {"v_cmd": a.v, "walk_s": a.walk, "reached_phase": n.phase, "policy_status_counts": n.status}
        for ph in ("stand", "walk"):
            s = rtf(n.clock, ph)
            r[f"rtf_{ph}"] = {"n": len(s), "mean": round(sum(s) / len(s), 3) if s else None,
                              "min": min(s) if s else None, "max": max(s) if s else None}
        tr = n.track
        if tr:
            r["max_tilt_deg"] = round(math.degrees(max(max(abs(x[5]), abs(x[6])) for x in tr)), 1)
            r["min_z"] = min(x[4] for x in tr)
            falls = [x for x in tr if x[4] < FALL_Z or abs(x[5]) > FALL_TILT or abs(x[6]) > FALL_TILT]
            r["fall"] = bool(falls)
            r["first_fall"] = falls[0] if falls else None
            w = [x for x in tr if x[0] == "walk"]
            if len(w) > 1:
                dt = w[-1][1] - w[0][1]
                dx, dy = w[-1][2] - w[0][2], w[-1][3] - w[0][3]
                r["walk_sim_s"] = round(dt, 2)
                r["walk_dx"], r["walk_dy"] = round(dx, 3), round(dy, 3)
                r["walk_speed_mps"] = round(math.hypot(dx, dy) / dt, 4) if dt > 0 else None
                r["speed_err_pct"] = round(100 * (r["walk_speed_mps"] - a.v) / a.v, 1) if dt > 0 else None
            r["start_xy"], r["end_xy"] = tr[0][2:4], tr[-1][2:4]
            try:
                f = json.load(open(a.flight))
                hv = f.get("hover", [])
            except (OSError, ValueError):
                hv = []
            r["path"] = tr[::25]
        r["complete"] = n.phase == "stop" and n.done
        r["wall_s"] = round(time.time() - n.wall0, 1)
        with open(a.out, "w") as fh:
            json.dump(r, fh, indent=1)
        print(json.dumps({k: r.get(k) for k in ("complete", "fall", "rtf_walk", "rtf_stand", "walk_speed_mps",
                                                "speed_err_pct", "walk_dx", "walk_dy", "max_tilt_deg", "min_z",
                                                "policy_status_counts")}))
        n.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if r.get("complete") and not r.get("fall") else 1)


if __name__ == "__main__":
    main()
