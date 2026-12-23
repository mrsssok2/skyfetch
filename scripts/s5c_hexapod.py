"""S5c hexapod phase in Gazebo (1 ms; flag ugv_fetch_chain; design.md §12.18). Runs skyfetch_core.fetch_chain on the
Gazebo hexapod: teleport-walk (set_pose), wrist RGB-D servo (S5b), top-down grasp, carry, put down.
The robot gets ONLY the handoff built from the drone phase (result, target estimate, map, recorded low cells, drone's
own end pose). Ground truth (gz model poses) is used for the slip measurement and the final score only.

usage (in the container, after scripts/s5c_hexapod.sh spawned everything):
  python3 scripts/s5c_hexapod.py OUT_DIR DRONE_DIR
"""
import json
import math
import os
import sys
import time

import yaml

sys.path.insert(0, "/home/ubuntu/skyfetch")
sys.path.insert(0, "/home/ubuntu/skyfetch/scripts")
sys.path.insert(0, "/home/ubuntu/skyfetch/third_party/gurdy_core")
import rclpy  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402

from s5a_grasp import (FINGERS, Rig, ServoRig, model_pose, set_pose, walk_carry, wrist_frame,  # noqa: E402
                       wrist_yaw_with_review)
from skyfetch_core import fetch_chain as FC  # noqa: E402
from skyfetch_core import grasp_topdown as T  # noqa: E402
from skyfetch_core import servo as SV  # noqa: E402
from skyfetch_core import world_spec as W  # noqa: E402
from skyfetch_core.config import load_yaml  # noqa: E402


def handoff_from_drone_dir(d: str, ask: dict) -> dict:
    j = json.load(open(os.path.join(d, "explore.json")))
    low = (j.get("low_obstacles") or {}).get("recorded_cells") or []
    pe = j.get("px4_end") or {}
    drone = {"result": j["result"], "target": {"estimate_xy": (j.get("target") or {}).get("estimate_xy")},
             "found_xy": j.get("found_xy"),
             "map": j["maps"]["mission_0.1"], "low_cells": low, "drone_xy": pe.get("xy"),
             "landed": pe.get("landed", False), "armed": pe.get("armed", True),
             "people": ((j.get("people") or {}).get("last") or []) if (j.get("people") or {}).get("flag") else []}
    return FC.make_handoff(drone, ask, own_position=os.environ.get("HANDOFF_OWN_POSITION", "false") == "true")


class GazeboPort:
    def __init__(self, node, base_z, target_name, out):
        self.swing_log = []                                # [sim t, GT object tilt, joint states] per settle frame
        self.swing_frames = []
        self.n, self.base_z, self.target, self.out = node, base_z, target_name, out
        self.walk_rows = []
        self.poses = []                                    # every commanded pose (route clearance report)
        self.teleports = 0
        self.scan, self.n_scans = None, 0                  # latest /scan (hexapod 2D lidar, flag ugv_door_crossing)
        if os.environ.get("UGV_DOOR_CROSSING", "false").lower() == "true" or \
                os.environ.get("UGV_LIDAR_GUARD", "false").lower() == "true":
            from sensor_msgs.msg import LaserScan
            node.create_subscription(LaserScan, "/scan", self._on_scan, 5)

    def _on_scan(self, m):
        self.scan = (self.n.sim, m)

    def measure_door(self, x, y, yaw, guess, normal):
        """Door edges in the hexapod's own lidar scan (skyfetch_core.ugv_doors.measure). The scan must be fresh
        (<= 0.3 s sim old; the robot stands at the approach point). Every scan used is saved for audit."""
        import math as m_
        from skyfetch_core import ugv_doors as UD
        u = load_yaml("mission.yaml")["ugv"]
        if self.scan is None or self.n.sim - self.scan[0] > 0.3:
            return None, "no fresh /scan"
        _, s = self.scan
        ang = [yaw + s.angle_min + k * s.angle_increment for k in range(len(s.ranges))]
        rng = [r if (m_.isfinite(r) and s.range_min <= r <= s.range_max) else m_.inf for r in s.ranges]
        d, why = UD.measure(x, y, ang, rng, guess, normal, u)
        self.n_scans += 1
        json.dump({"pose": [x, y, yaw], "guess": list(guess), "normal": list(normal), "angle_min": s.angle_min,
                   "angle_increment": s.angle_increment, "ranges": [None if not m_.isfinite(r) else round(r, 4) for r in rng],
                   "result": None if d is None else {"centre": list(d.centre), "normal": list(d.normal), "width": d.width},
                   "why": why}, open(os.path.join(self.out, f"door_scan_{self.n_scans}.json"), "w"))
        return d, why

    def own_scan(self):
        """Fresh own-lidar scan for the stop guard: (body-frame angles, ranges) newer than the last teleport, else None."""
        import math as m_
        t_need = self.n.sim
        w0 = time.time()
        while time.time() - w0 < 3.0:
            if self.scan is not None and self.scan[0] >= t_need:
                break
            self.n.spin_for(0.05)
        if self.scan is None or self.scan[0] < t_need:
            return None
        s = self.scan[1]
        ang = [s.angle_min + k * s.angle_increment for k in range(len(s.ranges))]
        rng = [r if (m_.isfinite(r) and s.range_min <= r <= s.range_max) else m_.inf for r in s.ranges]
        return ang, rng

    def now(self):
        return self.n.sim

    def pose(self):
        p = model_pose("gurdy")                            # localisation from the simulator (same limit as the drone, R14)
        return p[0], p[1], p[5]

    def teleport(self, x, y, yaw):
        set_pose("gurdy", x, y, self.base_z, yaw)
        self.teleports += 1
        self.poses.append((round(x, 3), round(y, 3), round(yaw, 3)))

    def wait(self, s):
        self.n.spin_for(s)

    def arm(self, qs, dt):
        return self.n.arm(qs, dt)

    def gripper(self, effort):
        self.n.gripper(effort)

    def fingers(self):
        return [self.n.js.get(f) for f in FINGERS]

    def servo(self, cls, prior_xy):
        self.n.arm([SV.view_q(cls)], 2.0)
        self.n.spin_for(1.0)
        try:
            r = SV.run(ServoRig(self.n, self.base_z), cls, prior_xy=prior_xy)
        except Exception as e:                             # noqa: BLE001 - recorded as a servo failure
            return {"ok": False, "code": f"exception {e!r}", "steps": None, "xy": None}
        xy = None if r.obs is None or r.obs.xy is None else [float(v) for v in r.obs.xy]
        return {"ok": bool(r.ok), "code": r.code, "steps": r.steps, "xy": xy}

    def walk(self, pts, yaw, speed, door=None, guard=None):  # design.md §12.19: real walking (gurdy2 policy)
        cls = self.target.split("_", 1)[1].rsplit("_", 1)[0]         # obj_<class>_<colour>
        fine = os.path.join(self.out, "carry_walk_fine.json") if os.environ.get("WALK_FINE") == "1" else None
        r = walk_carry(self.n, self.target, pts, yaw, speed=speed, cls=cls, door=door, guard=guard, fine_out=fine)
        self.walk_rows = r.pop("rows")
        rp = model_pose("gurdy")
        if rp:
            self.base_z = rp[2]                            # later teleports (back-off) at the standing height
        return r

    def wrist_yaw(self, cls, aim_xy):                       # flag ugv_wrist_yaw
        import numpy as np
        dec = wrist_yaw_with_review(self.n, self.base_z, cls, tuple(aim_xy))
        rp, op = model_pose("gurdy"), model_pose(self.target)  # REPORT ONLY: true handle yaw for the error
        e = dec.get("yaw_est") or {}
        if rp and op and e.get("yaw") is not None:
            from skyfetch_core import toolbox_yaw as TY
            per = TY.WY.PERIOD.get(cls, math.pi)
            tb = (op[5] - rp[5]) % per
            dec["err_deg_report_only"] = round(math.degrees(TY.circ_err(e["yaw"], tb, per)), 2)
        return json.loads(json.dumps(dec, default=lambda o: o.tolist() if isinstance(o, np.ndarray) else str(o)))

    def swing_frame(self):
        """flag put_down_settle: (sim t, wrist depth). Ground-truth object tilt logged next to it: REPORT ONLY."""
        import numpy as np
        if os.environ.get("DEV_SWING_KICK") == "1" and self.swing_frames and not getattr(self, "_kicked", False) \
                and len(self.swing_log) == 1:          # DEV diagnostic only: a short yaw pulse to make the object swing
            from geometry_msgs.msg import Twist
            self._kicked = True
            t_end = self.n.sim + 0.8
            while self.n.sim < t_end:
                m = Twist()
                m.angular.z = 0.6
                self.n.cmd_vel.publish(m)
                self.n.spin_for(0.05)
            self.n.cmd_vel.publish(Twist())
            trace, t_end = [], self.n.sim + 10.0                # 10 s of joint states + GT tilt after the pulse
            while self.n.sim < t_end:
                self.n.spin_for(0.05)
                o = model_pose(self.target)
                trace.append([round(self.n.sim, 3), None if o is None else [round(v, 5) for v in o[3:6]],
                              getattr(self.n, "js_full", None)])
            json.dump(trace, open(os.path.join(self.out, "swing_kick_trace.json"), "w"))
        d, _, _ = wrist_frame(self.n)
        o = model_pose(self.target)
        self.swing_log.append([round(self.n.sim, 3), None if o is None else round(max(abs(o[3]), abs(o[4])), 4),
                               getattr(self.n, "js_full", None)])        # joint states: to find a robot-side signal
        self.swing_frames.append(np.asarray(d, np.float32))
        np.save(os.path.join(self.out, "settle_frames.npy"), np.stack(self.swing_frames))
        return self.n.sim, d

    def held_check(self, cls, per_class=False, fingers_first=False):
        import numpy as np
        from skyfetch_core import held_check as HC
        d, K, Tm = wrist_frame(self.n)
        np.save(os.path.join(self.out, "held_check_depth.npy"), d)
        f = self.fingers()
        np.save(os.path.join(self.out, "held_check_T.npy"), np.asarray(Tm))       # replayable later
        r = HC.check(d, K, Tm, cls, fingers=f, per_class=per_class, fingers_first=fingers_first)
        r["fingers"] = f
        return r

    def confirm_put_down(self, cls, aim_xy):
        import numpy as np
        cfg = load_yaml("mission.yaml")["fetch_chain"]
        self.n.arm([SV.view_q(cls)], 2.0)
        self.n.spin_for(1.0)
        d, K, Tm = wrist_frame(self.n)
        np.save(os.path.join(self.out, "put_down_check_depth.npy"), d)
        o = SV.observe(cls, d, K, Tm, prior_xy=tuple(aim_xy))
        if not o.ok or o.xy is None:
            return {"ok": False, "why": f"not observed ({o.reason if hasattr(o, 'reason') else ''})"}
        err = math.hypot(o.xy[0] - aim_xy[0], o.xy[1] - aim_xy[1])
        res = {"xy": [float(v) for v in o.xy], "err_m": round(err, 4)}
        res["ok"] = err <= cfg["confirm_tol_m"]
        if not res["ok"]:
            res["why"] = f"seen {err:.3f} m from where it was put"
        return res

    def measure(self):                                     # GROUND TRUTH, report only (slip)
        r, o = model_pose("gurdy"), model_pose(self.target)
        if r is None or o is None:
            return None
        b = T.world_to_base((r[0], r[1], r[5]), (o[0], o[1]))
        return (b[0], b[1], o[2] - r[2])


def main():
    out, ddir = sys.argv[1], sys.argv[2]
    sc = yaml.safe_load(open(os.path.join(ddir, "scenario.yaml")))["scenarios"][0]
    cfg = load_yaml("mission.yaml")
    h = handoff_from_drone_dir(ddir, sc["ask"])
    json.dump(h, open(os.path.join(out, "handoff.json"), "w"))
    names = [l.split("\t")[0] for l in open(os.path.join(ddir, "objects.tsv")) if not l.startswith("ARGS")]
    t = sc.get("target")
    tname = f"obj_{t['class']}_{t['color'] or 'none'}" if t else None
    from gurdy_core.robot import load_robot
    base_z = load_robot("/home/ubuntu/skyfetch/ros2_ws/src/gurdy_description/config/robot.yaml").stance["body_height"] + 0.005
    rclpy.init()
    node = Rig()
    # reliability pass (user 2026-12-22): a hang becomes FAILED_TIMEOUT, the run always ends with a result
    import threading
    from skyfetch_core.watchdog import ProgressWatchdog
    wd = ProgressWatchdog(stall_s=900.0, sim_stall_s=120.0, budget_s=2700.0, wall0=time.time())
    node.create_subscription(Clock, "/clock", lambda m: wd.clock(m.clock.sec + m.clock.nanosec * 1e-9, time.time()), 10)

    def watch():
        while True:
            time.sleep(5.0)
            why = wd.check(time.time())
            if why:
                json.dump({"chain": {"result": "FAILED_TIMEOUT", "why": why, "phases": [], "events": []},
                           "timeout": why}, open(os.path.join(out, "hexapod.json"), "w"), indent=1)
                print("RESULT " + json.dumps({"result": "FAILED_TIMEOUT", "why": why}), flush=True)
                os._exit(3)
    threading.Thread(target=watch, daemon=True).start()
    if not node.ac.wait_for_server(timeout_sec=60):
        json.dump({"chain": {"result": "FAILED_TIMEOUT", "why": "arm action server not available", "phases": [],
                             "events": []}}, open(os.path.join(out, "hexapod.json"), "w"), indent=1)
        os._exit(3)
    wd.note("arm server", time.time())
    node.spin_for(1.0)
    start = {n: model_pose(n) for n in names}
    w0, s0 = time.time(), node.sim
    rp = model_pose("gurdy")                               # S5c probe: teleport at the MEASURED standing height
    port = GazeboPort(node, rp[2] if rp else base_z, tname, out)  # (nominal 0.115 lifted the body 7.5 mm every step)
    for meth in ("pose", "teleport", "wait", "arm", "gripper", "fingers", "servo", "walk", "wrist_yaw", "held_check", "swing_frame",
                 "confirm_put_down", "measure_door", "own_scan", "measure"):
        f0 = getattr(port, meth, None)
        if f0 is not None:
            def wrapped(*a, _f=f0, _m=meth, **k):
                r = _f(*a, **k)
                wd.note(_m, time.time())                    # progress = a port call returned
                return r
            setattr(port, meth, wrapped)
    env = lambda k: os.environ.get(k, "false").lower() == "true"          # noqa: E731
    flags = {"ugv_door_crossing": env("UGV_DOOR_CROSSING"), "ugv_wrist_yaw": env("UGV_WRIST_YAW"),
             "held_check_per_class": env("HELD_PER_CLASS"), "ugv_unknown_blocked": env("UGV_UNKNOWN_BLOCKED"),
             "ugv_lidar_stop_guard": env("UGV_LIDAR_GUARD"), "people_input": env("PEOPLE_INPUT"),
             "carry_cmd_smoothing": env("CARRY_SMOOTH"), "held_check_fingers_first": env("HELD_FINGERS_FIRST"),
             "wrist_yaw_square": env("WRIST_YAW_SQUARE"), "grip_width_regrasp": env("GRIP_REGRASP"),
             "put_down_settle": env("PUT_DOWN_SETTLE")}
    try:
        rec = FC.Chain(port, cfg, flags=flags).run(h)
    except Exception:                                   # INC-2026-12-23-02: a crash is reported as a crash
        import traceback
        tb = traceback.format_exc()
        print(tb, flush=True)
        json.dump({"chain": {"result": "FAILED_CRASH", "why": tb.strip().splitlines()[-1][:300], "phases": [],
                             "events": []}, "traceback": tb}, open(os.path.join(out, "hexapod.json"), "w"), indent=1)
        print("RESULT " + json.dumps({"result": "FAILED_CRASH"}), flush=True)
        os._exit(4)
    rec["flags"] = flags
    wall, sim = time.time() - w0, node.sim - s0
    node.spin_for(2.0)
    end = {n: model_pose(n) for n in names}
    res = {"chain": rec, "hexapod_sim_s": round(sim, 1), "hexapod_wall_s": round(wall, 1),
           "rtf": round(sim / wall, 3) if wall > 0 else None, "teleports": port.teleports,
           "objects_start": start, "objects_end": end, "target_name": tname}
    if tname and end.get(tname) and start.get(tname):
        e, s = end[tname], start[tname]
        res["target_final"] = {"xy": [round(e[0], 4), round(e[1], 4)], "z": round(e[2], 4),
                               "dz_vs_rest": round(e[2] - s[2], 4), "tilt_rad": round(max(abs(e[3]), abs(e[4])), 3),
                               "home_dist_m": round(math.hypot(e[0] - W.HOME[0], e[1] - W.HOME[1]), 4)}
    res["others_moved_m"] = {n: round(math.hypot(end[n][0] - start[n][0], end[n][1] - start[n][1]), 4)
                             for n in names if n != tname and end.get(n) and start.get(n)}
    cl = [W.dist_to_walls(x, y) - T.FOOT_R for x, y, _ in port.poses]
    res["min_wall_clearance_truth_m"] = round(min(cl), 3) if cl else None     # footprint edge to the true walls
    res["max_slip_m"] = max(rec["slip"]) if rec["slip"] else None
    res["fingers_end"] = port.fingers()
    res["walk_rows"] = port.walk_rows
    res["swing_log"] = port.swing_log
    from skyfetch_core.s5c_report import door_crossings          # ground truth, report only
    res["door_crossings"] = {"door_mode": flags["ugv_door_crossing"],
                             "teleport": door_crossings([p[:2] for p in port.poses]),
                             "walk": door_crossings([(r_["x"], r_["y"]) for r_ in (port.walk_rows or [])])}
    json.dump(res, open(os.path.join(out, "hexapod.json"), "w"), indent=1, default=str)
    print("RESULT " + json.dumps({k: res.get(k) for k in ("hexapod_sim_s", "hexapod_wall_s", "rtf", "target_final",
                                                          "others_moved_m", "max_slip_m", "min_wall_clearance_truth_m")}
                                 | {"result": rec["result"], "why": rec.get("why"), "phases": rec["phases"]}, default=str))
    rclpy.shutdown()


if __name__ == "__main__":
    main()
