#!/usr/bin/env python3
"""S7 smoke probe (inside the container): /skyfetch/people message age (sim clock - stamp) over 10 s, then a
set_pose of the mannequin and the sim-time delay until the people input reports it. Prints one JSON line."""
import json
import math
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from rosgraph_msgs.msg import Clock


class Probe(Node):
    def __init__(self):
        super().__init__("people_probe")
        self.sim, self.ages, self.last = None, [], None
        self.create_subscription(Clock, "/clock", lambda m: setattr(self, "sim", m.clock.sec + m.clock.nanosec * 1e-9), 10)
        self.create_subscription(PoseArray, "/skyfetch/people", self.on_people, 10)

    def on_people(self, m):
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.sim is not None:
            self.ages.append(self.sim - st)
        self.last = [(p.position.x, p.position.y) for p in m.poses]


def main():
    rclpy.init()
    n = Probe()
    w0 = time.time()
    while time.time() - w0 < 10:
        rclpy.spin_once(n, timeout_sec=0.05)
    ages = sorted(n.ages)
    tx, ty = float(sys.argv[1]), float(sys.argv[2])
    s0 = n.sim
    subprocess.run(["gz", "service", "-s", "/world/skyfetch_lab/set_pose", "--reqtype", "gz.msgs.Pose", "--reptype",
                    "gz.msgs.Boolean", "--timeout", "3000", "--req", f'name: "mannequin", position: {{x: {tx}, y: {ty}, z: 0}}'],
                   capture_output=True, timeout=10)
    seen = None
    w0 = time.time()
    while time.time() - w0 < 10:
        rclpy.spin_once(n, timeout_sec=0.02)
        if n.last and any(math.hypot(p[0] - tx, p[1] - ty) < 0.05 for p in n.last):
            seen = round(n.sim - s0, 3)
            break
    print(json.dumps({"msgs": len(ages), "age_median_s": round(ages[len(ages) // 2], 3) if ages else None,
                      "age_max_s": round(ages[-1], 3) if ages else None, "move_seen_after_sim_s": seen, "last": n.last}))


if __name__ == "__main__":
    main()
