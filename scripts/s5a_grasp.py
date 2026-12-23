"""S5a grasp dev runs (user-approved plan 2026-12-21): hexapod + arm at 1 ms, each object ALONE in skyfetch_lab,
minimal top-down grasp (skyfetch_core.grasp_topdown: gurdy3 analytic IK, direct joint goals, contact grip).
Mode A: the robot placed on the TRUE object position. Mode B: placed on an estimate 2 cm off (the drone's measured
median error), the arm aims at the estimate. n tries per object per mode. One JSON line per try + summary.json.
Runs in the container after scripts/s5a_grasp.sh spawned the hexapod (name gurdy) and bridged /clock.
"""
import json
import math
import os
import re
import subprocess
import sys
import threading
import time

import rclpy
import yaml
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, JointState
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float64MultiArray
from trajectory_msgs.msg import JointTrajectoryPoint

sys.path.insert(0, "/home/ubuntu/skyfetch")
from skyfetch_core import grasp_topdown as T  # noqa: E402
from skyfetch_core import perception  # noqa: E402

MODE_OFFSETS = {"A": [(0.0, 0.0)] * 5, "B": T.MODE_B_OFFSETS,                       # B: 2 cm (S5a)
                "C": [(3.5 * x, 3.5 * y) for x, y in T.MODE_B_OFFSETS],          # C: 7 cm, the drone's real error
                "D": [(5.0 * x, 5.0 * y) for x, y in T.MODE_B_OFFSETS],          # D: 10 cm (servo range, user 2026-12-21)
                "E": [(7.5 * x, 7.5 * y) for x, y in T.MODE_B_OFFSETS]}          # E: 15 cm (d2 drone error 0.149 m)

WORLD = "skyfetch_lab"
ARM = ["arm_yaw", "arm_shoulder", "arm_elbow", "arm_wrist_pitch", "arm_wrist_roll"]
FINGERS = ["arm_finger_left_joint", "arm_finger_right_joint"]
GRIP_CLOSE, GRIP_OPEN = -3.0, 2.0      # N per finger (gurdy3 phase9g: + = open)
KEEP_Z = os.environ.get("KEEP_Z", "1") == "1"   # carry probe: teleport at the measured standing height


def gz(*args, timeout=10):
    return subprocess.run(["gz", *args], capture_output=True, text=True, timeout=timeout).stdout


def model_pose(name, tries: int = 5):
    """(x, y, z, roll, pitch, yaw) or None after `tries` failed queries (first S5a run: one transient None crashed it)."""
    for _ in range(tries):
        try:
            out = gz("model", "-m", name, "-p")
        except subprocess.TimeoutExpired:
            continue
        m = re.search(r"\[\s*([-\d.e]+)\s+([-\d.e]+)\s+([-\d.e]+)\s*\]\s*\n\s*\[\s*([-\d.e]+)\s+([-\d.e]+)\s+([-\d.e]+)", out)
        if m:
            return tuple(float(v) for v in m.groups())
        time.sleep(0.2)
    return None


def set_pose(name, x, y, z, yaw=0.0):
    req = (f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
           f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2):.9f}, w: {math.cos(yaw / 2):.9f}}}')
    return "data: true" in gz("service", "-s", f"/world/{WORLD}/set_pose", "--reqtype", "gz.msgs.Pose",
                              "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req)


class PoseSampler:
    """Background polling of one model's pose (gz model -p), with sim time stamps from the node clock."""

    def __init__(self, node, name):
        self.node, self.name, self.rows, self.on = node, name, [], False
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()

    def _loop(self):
        while True:
            if self.on:
                p = model_pose(self.name)
                if p:
                    self.rows.append((self.node.sim, p))
            else:
                time.sleep(0.05)


class Rig(Node):
    def __init__(self):
        super().__init__("s5a_grasp", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.sim, self.js = 0.0, {}
        self.create_subscription(Clock, "/clock", lambda m: setattr(self, "sim", m.clock.sec + m.clock.nanosec * 1e-9), 10)
        self.create_subscription(JointState, "/joint_states", self._js, 20)
        self.ac = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.grip = self.create_publisher(Float64MultiArray, "/gripper_controller/commands", 2)
        self.trig = self.create_publisher(Bool, "/wrist_camera/trigger", 2)
        self.cmd_vel = self.create_publisher(Twist, "/cmd_vel", 10)     # gurdy2 walking policy (S5c carry walk)
        self.depth, self.K = None, None
        self.create_subscription(Image, "/wrist_camera/depth_image", self._depth, 2)
        self.create_subscription(CameraInfo, "/wrist_camera/camera_info",
                                 lambda m: setattr(self, "K", (m.k[0], m.k[4], m.k[2], m.k[5])), 2)

    def _depth(self, m):
        self.depth = (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                      perception.image_depth(m.height, m.width, m.step, m.encoding, m.data))

    def q_arm(self):
        return [self.js.get(n, 0.0) for n in ARM]

    def _js(self, m):
        for n, p in zip(m.name, m.position):
            self.js[n] = p
        self.js_full = {"names": list(m.name), "pos": list(m.position), "vel": list(m.velocity), "eff": list(m.effort)}

    def spin_for(self, sim_s):
        t0 = self.sim
        w0 = time.time()
        while self.sim - t0 < sim_s and time.time() - w0 < 60 + 20 * sim_s:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait(self, fut, timeout):
        w0 = time.time()
        while not fut.done() and time.time() - w0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.02)
        return fut.result() if fut.done() else None

    def arm(self, qs, dt):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = ARM
        for k, q in enumerate(qs):
            p = JointTrajectoryPoint()
            p.positions = [float(v) for v in q]
            tt = dt * (k + 1)
            p.time_from_start.sec, p.time_from_start.nanosec = int(tt), int((tt % 1) * 1e9)
            g.trajectory.points.append(p)
        h = self.wait(self.ac.send_goal_async(g), 30)
        if h is None or not h.accepted:
            return "not accepted"
        r = self.wait(h.get_result_async(), 120)
        return {4: "SUCCEEDED", 6: "ABORTED"}.get(r.status, str(r.status)) if r else "no result"

    def gripper(self, effort):
        m = Float64MultiArray()
        m.data = [float(effort), float(effort)]
        for _ in range(3):
            self.grip.publish(m)
            rclpy.spin_once(self, timeout_sec=0.02)


class ServoRig:
    """gurdy3 VisualServo robot interface on the Gazebo hexapod: triggered wrist depth frames, teleport body steps."""

    def __init__(self, node, base_z):
        self.n, self.base_z = node, base_z

    def now(self):
        return self.n.sim

    def wrist_view(self):
        a, _ = T.load()
        t0 = self.n.sim
        w0 = time.time()
        while time.time() - w0 < 5.0:
            self.n.trig.publish(Bool(data=True))
            self.n.spin_for(0.15)
            if self.n.depth is not None and self.n.depth[0] > t0 and self.n.K is not None:
                import numpy as np
                return self.n.depth[1], self.n.K, T.A.T_base_wrist_optical(a, np.array(self.n.q_arm()))
        raise RuntimeError("no wrist depth frame after the trigger")

    def step(self, dx, dy):
        p = model_pose("gurdy")
        x, y, yaw = p[0], p[1], p[5]
        c, s = math.cos(yaw), math.sin(yaw)
        set_pose("gurdy", x + c * dx - s * dy, y + s * dx + c * dy, self.base_z, yaw)
        self.n.spin_for(2.0)


def carry(node, name, base_z, step, dist=1.0, direction=(-1.0, 0.0), turn=0.5, yaw_step=0.05, speed=0.08):
    """S5c carry-slip probe: while holding, teleport the robot `dist` m in `step` m steps (world direction, yaw kept),
    then turn `turn` rad in yaw_step steps; physics runs step/speed sim s between steps. After every step: the object
    in the base frame (ground truth, report only) and the fingers. -> dict."""
    rp = model_pose("gurdy")
    x, y, yaw = rp[0], rp[1], rp[5]

    def obj_b():
        r, o = model_pose("gurdy"), model_pose(name)
        if r is None or o is None:
            return None
        b = T.world_to_base((r[0], r[1], r[5]), (o[0], o[1]))
        return (b[0], b[1], o[2] - r[2])

    m0 = obj_b()
    rows, n = [], max(1, round(dist / step))
    plan = [(x + direction[0] * dist * k / n, y + direction[1] * dist * k / n, yaw, step / speed) for k in range(1, n + 1)]
    nt = max(1, round(abs(turn) / yaw_step))
    xe, ye = plan[-1][0], plan[-1][1]
    plan += [(xe, ye, yaw + turn * k / nt, yaw_step * 0.26 / speed) for k in range(1, nt + 1)]
    w0, t0 = time.time(), node.sim
    zs = rp[2]                       # S5c probe 1: teleporting at the nominal base_z (0.115) lifted the standing body
    for i, (px, py, pyaw, dt) in enumerate(plan):   # (0.1075) 7.5 mm every step -> the can dropped / tilted
        set_pose("gurdy", px, py, zs if KEEP_Z else base_z, pyaw)
        node.spin_for(dt)
        m = obj_b()
        f = [node.js.get(j) for j in FINGERS]
        rows.append({"i": i, "turn": i >= n, "slip": None if m is None or m0 is None else round(math.dist(m, m0), 4),
                     "dz": None if m is None or m0 is None else round(m[2] - m0[2], 4),
                     "fingers": [None if v is None else round(v, 4) for v in f]})
        if m is not None and m0 is not None and math.dist(m, m0) > 0.03:
            break
    sl = [r["slip"] for r in rows if r["slip"] is not None]
    return {"step": step, "n_steps": len(rows), "planned": len(plan), "max_slip": max(sl) if sl else None,
            "final_slip": sl[-1] if sl else None, "dropped": bool(sl and sl[-1] > 0.03),
            "max_slip_turn": max([r["slip"] for r in rows if r["turn"] and r["slip"] is not None] or [0.0]),
            "sim_s": round(node.sim - t0, 1), "wall_s": round(time.time() - w0, 1), "rows": rows}


def wrist_yaw_with_review(node, base_z, cls, aim, save=None):
    """Toolbox handle yaw (flag ugv_wrist_yaw): read at the servo view; partial / unsure -> move the arm to the pose
    aimed at the measured object (toolbox_yaw.review_q) and read again; still partial -> refuse (user 2026-12-21).
    save = path prefix: each yaw frame saved (<prefix>_<view>_{depth,T,q}.npy) + the review arm result."""
    import numpy as np
    from skyfetch_core import toolbox_yaw as TY
    info = {}

    def keep(view, fr):
        if save and fr is not None:
            d, K, Tm = fr
            np.save(f"{save}_{view}_depth.npy", d)
            np.save(f"{save}_{view}_T.npy", Tm)
            np.save(f"{save}_{view}_q.npy", np.array(node.q_arm()))
        return fr

    def review():
        q = TY.review_q(cls, aim)
        if q is None:
            return None
        info["review_arm"] = node.arm([q], 2.0)
        node.spin_for(1.0)
        info["review_q_meas"] = [round(float(v), 4) for v in node.q_arm()]
        return keep("review", ServoRig(node, base_z).wrist_view())
    dec = TY.decide_with_review(lambda: keep("first", ServoRig(node, base_z).wrist_view()), review, cls, aim)
    dec.update(info)
    dec["review_q"] = TY.review_q(cls, aim) if dec.get("views") == 2 else None
    return dec


def wrist_frame(node):
    """One triggered wrist depth frame -> (depth, K, T_base_opt) (ServoRig.wrist_view)."""
    return ServoRig(node, 0.0).wrist_view()


def _tilt_axes(obj_rpy, robot_yaw):
    """Object tilt split into rotation about the robot's base x and base y (the fingers close along base y)."""
    import numpy as np
    r, p, y = obj_rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    zw = np.array([cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr])      # object z axis in the world
    c, s = math.cos(-robot_yaw), math.sin(-robot_yaw)
    zb = np.array([c * zw[0] - s * zw[1], s * zw[0] + c * zw[1], zw[2]])
    return math.atan2(-zb[1], zb[2]), math.atan2(zb[0], zb[2])


def walk_carry(node, name, pts, yaw_hold, speed=0.08, timeout_s=None, cls=None, door=None, guard=None, fine_out=None):
    """S5c carry walk with the gurdy2 policy (design.md §12.19). Fix of INC-2026-12-21-07: the pose comes from the
    ground-truth odometry topic and /cmd_vel is re-published on a 20 Hz sim-time timer (skyfetch_core.carry_walker);
    INC-2026-12-21-09: the walk stops as soon as the fingers close. The held object's pose (ground truth, report only)
    is sampled in a background thread: slip, dz and tilt about base x / base y."""
    from nav_msgs.msg import Odometry
    from skyfetch_core.carry_walker import CarryWalker
    w = CarryWalker(pts, speed, yaw_hold, door=door, guard=guard)   # door: flag ugv_door_crossing; guard: ugv_lidar_stop_guard
    L = sum(math.dist(a[:2], b[:2]) for a, b in zip(pts, pts[1:]))
    min_mps = yaml.safe_load(open("/home/ubuntu/skyfetch/config/mission.yaml"))["fetch_chain"]["carry_walk_min_mps"]
    timeout_s = timeout_s or L / min_mps + 60.0

    def on_odom(m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        w.on_pose(node.sim, m.pose.pose.position.x, m.pose.pose.position.y, yaw)
    sub = node.create_subscription(Odometry, "/odom/ground_truth", on_odom, 20)
    sub_scan = None
    if guard is not None:                                  # own 2D lidar for the stop guard
        from sensor_msgs.msg import LaserScan

        def on_scan(s):
            ang = [s.angle_min + k * s.angle_increment for k in range(len(s.ranges))]
            rng = [r if (math.isfinite(r) and s.range_min <= r <= s.range_max) else math.inf for r in s.ranges]
            w.on_scan(node.sim, ang, rng)
        sub_scan = node.create_subscription(LaserScan, "/scan", on_scan, 5)
    sent = []
    fine = {"cmd": [], "pose": []} if fine_out else None
    sub_fine = None
    if fine is not None:                              # diagnostic: object + base pose from gz dynamic_pose/info
        from tf2_msgs.msg import TFMessage

        def on_dyn(m):
            o = b = None
            if not fine.get("names"):
                fine["names"] = sorted({tf.child_frame_id for tf in m.transforms})[:80]
            for tf in m.transforms:
                n_ = tf.child_frame_id
                if n_ == name or n_.endswith("/" + name) or n_ == f"{name}::link" or n_.startswith(name + "::"):
                    o = o or tf.transform
                elif n_ == "gurdy" or n_ in ("gurdy::base_link", "base_link"):
                    b = b or tf.transform
            if o is not None and b is not None:
                q, qb = o.rotation, b.rotation
                fine["pose"].append([round(node.sim, 4), round(o.translation.x, 5), round(o.translation.y, 5),
                                     round(o.translation.z, 5), round(q.x, 5), round(q.y, 5), round(q.z, 5), round(q.w, 5),
                                     round(b.translation.x, 5), round(b.translation.y, 5), round(b.translation.z, 5),
                                     round(qb.x, 5), round(qb.y, 5), round(qb.z, 5), round(qb.w, 5)])
        sub_fine = node.create_subscription(TFMessage, "/world/skyfetch_lab/dynamic_pose/info", on_dyn, 50)
        # the bridged poses carry no names: record the gz text stream (with names) too; this process stops it below
        gz_echo = subprocess.Popen(["gz", "topic", "-e", "-t", "/world/skyfetch_lab/dynamic_pose/info"],
                                   stdout=open(fine_out + ".gz.txt", "w"), stderr=subprocess.DEVNULL)

    def on_timer():
        if cls is not None:
            w.on_fingers(node.sim, T.fingers_apart([node.js.get(j) for j in FINGERS], cls))
        vx, vy, wz = w.tick(node.sim)
        if fine is not None:
            fine["cmd"].append([round(node.sim, 4), round(vx, 4), round(vy, 4), round(wz, 4)])
            fine.setdefault("fingers", []).append([round(node.sim, 4)] + [None if node.js.get(j) is None else
                                                                          round(node.js.get(j), 5) for j in FINGERS])
        m = Twist()
        m.linear.x, m.linear.y, m.angular.z = float(vx), float(vy), float(wz)
        node.cmd_vel.publish(m)
        sent.append(node.sim)
    tmr = node.create_timer(w.period_s, on_timer)
    rows, stop = [], [False]
    o0 = []

    def sampler():
        while not stop[0]:
            ta = node.sim
            r, o = model_pose("gurdy"), model_pose(name)
            pair_dt = node.sim - ta                   # sim time spent on the two queries (unsynchronised poses)
            if r is None or o is None:
                continue
            b = T.world_to_base((r[0], r[1], r[5]), (o[0], o[1]))
            ob = (b[0], b[1], o[2] - r[2])
            if not o0:
                o0.append(ob)
            tx, ty = _tilt_axes(o[3:6], r[5])
            rows.append({"t": round(node.sim - t0, 2), "x": round(r[0], 4), "y": round(r[1], 4), "yaw": round(r[5], 4),
                         "roll": round(r[3], 4), "pitch": round(r[4], 4), "z": round(r[2], 4),
                         "slip": round(math.dist(ob, o0[0]), 4), "dz": round(ob[2] - o0[0][2], 4),
                         "tilt_bx": round(tx, 4), "tilt_by": round(ty, 4),
                         "obj_tilt": round(max(abs(o[3]), abs(o[4])), 4), "pair_dt": round(pair_dt, 3)})
    t0, w0 = node.sim, time.time()
    th = threading.Thread(target=sampler, daemon=True)
    th.start()
    no_odom = False
    while node.sim - t0 < timeout_s and not w.done:
        rclpy.spin_once(node, timeout_sec=0.02)
        if w.pose is None and node.sim - t0 > 5.0:
            no_odom = True                                # bridge missing: do not wait for the timeout
            break
    stop[0] = True
    node.destroy_timer(tmr)
    for _ in range(5):
        node.cmd_vel.publish(Twist())
        node.spin_for(0.1)
    node.destroy_subscription(sub)
    if sub_scan is not None:
        node.destroy_subscription(sub_scan)
    if sub_fine is not None:
        node.destroy_subscription(sub_fine)
        gz_echo.terminate()
        gz_echo.wait(timeout=10)
        json.dump(fine, open(fine_out, "w"))
    th.join(timeout=10)
    node.spin_for(1.0)
    r = model_pose("gurdy")
    gaps = [b - a for a, b in zip(sent, sent[1:])]
    dist = sum(math.dist((a["x"], a["y"]), (b["x"], b["y"])) for a, b in zip(rows, rows[1:]))
    T_ = rows[-1]["t"] if rows else 0.0
    net = math.dist(pts[0][:2], (r[0], r[1])) if r else None
    PAIR_MAX = 0.25                                    # robot + object poses farther apart in sim time: not a slip sample
    sl = [x["slip"] for x in rows if x.get("pair_dt", 0.0) <= PAIR_MAX]
    return {"done": bool(w.f.done and not w.f.aborted and not w.aborted), "aborted": bool(w.aborted or w.f.aborted),
            "abort_why": w.abort_why if w.aborted else w.f.abort_why, "guard_stop": w.guard_stop,
            "no_scan_ticks": w.no_scan_ticks, "doors": w.f.doors, "no_odometry": no_odom, "abort_t": None if w.abort_t is None else round(w.abort_t - t0, 2),
            "path_m": round(L, 3), "walked_m": round(dist, 3), "net_m": None if net is None else round(net, 3),
            "sim_s": round(node.sim - t0, 1), "wall_s": round(time.time() - w0, 1),
            "mean_speed": round(dist / T_, 4) if T_ else None, "rtf": round((node.sim - t0) / (time.time() - w0), 3),
            "cmd_period_max_s": round(max(gaps), 3) if gaps else None, "cmd_ticks": w.ticks, "stale_ticks": w.stale_ticks,
            "end_err_m": None if r is None else round(math.hypot(r[0] - pts[-1][0], r[1] - pts[-1][1]), 4),
            "max_slip": max(sl) if sl else None, "final_slip": sl[-1] if sl else None,
            "slip_rows_dropped": sum(1 for x in rows if x.get("pair_dt", 0.0) > PAIR_MAX),
            "max_pair_dt": max([x.get("pair_dt", 0.0) for x in rows] or [0.0]),
            "max_dz_drop": round(-min([x["dz"] for x in rows] or [0.0]), 4),
            "max_tilt_bx": max([abs(x["tilt_bx"]) for x in rows] or [0.0]),
            "max_tilt_by": max([abs(x["tilt_by"]) for x in rows] or [0.0]),
            "max_obj_tilt": max([x["obj_tilt"] for x in rows] or [0.0]),
            "max_body_tilt": max([max(abs(x["roll"]), abs(x["pitch"])) for x in rows] or [0.0]),
            "min_body_z": min([x["z"] for x in rows] or [0.0]), "rows": rows}


def walk_probe(node, name, base_z, out, tag, wps, ig, dist=1.0, direction=(-1.0, 0.0)):
    """Holding the object: wrist frame (held) -> walk `dist` m -> frame (held after walk) -> lower, open, rise, close
    (object below, gripper empty) -> frame -> teleport 0.3 m aside -> frame (empty floor). Frames saved as .npy."""
    import numpy as np
    res = {}

    def save(k):
        d, K, Tm = wrist_frame(node)
        np.save(os.path.join(out, f"{tag}_{k}_depth.npy"), d)
        np.save(os.path.join(out, f"{tag}_{k}_T.npy"), np.asarray(Tm))
        res.setdefault("frames", {})[k] = {"K": list(K), "fingers": [node.js.get(j) for j in FINGERS]}
    save("held")
    r = model_pose("gurdy")
    # cone-drop diagnostic (2026-12-22): WALK_DIST, WALK_DIR=dx,dy (world), WALK_KCT (cross-track k as the chain: 8)
    dist = float(os.environ.get("WALK_DIST", dist))
    if os.environ.get("WALK_DIR"):
        direction = tuple(float(v) for v in os.environ["WALK_DIR"].split(","))
        k_ = math.hypot(*direction)
        direction = (direction[0] / k_, direction[1] / k_)
    kct = float(os.environ.get("WALK_KCT", "0"))
    pts = [(r[0], r[1]), (r[0] + direction[0] * dist, r[1] + direction[1] * dist)]
    spd = float(os.environ.get("WALK_SPEED", "0.08"))   # cone time-box (user 2026-12-22): slower carry
    res["walk_cfg"] = {"dist": dist, "dir": list(direction), "k_ct": kct, "speed": spd}
    res["walk"] = walk_carry(node, name, pts, r[5], speed=spd, cls=name.split("_", 1)[1].rsplit("_", 1)[0],
                             door=({"k_ct": kct, **({"smooth_tau": 0.5, "accel": 0.1} if os.environ.get("WALK_SMOOTH") == "1"
                                                   else {})} if kct else None), fine_out=os.path.join(out, f"{tag}_walk_fine.json")
                             if os.environ.get("WALK_FINE") == "1" else None)
    save("held_after_walk")
    node.arm(list(reversed(wps[ig:-1])), 0.4)
    node.spin_for(0.5)
    node.gripper(GRIP_OPEN)
    node.spin_for(1.0)
    node.arm(wps[ig + 1:], 0.4)
    node.gripper(GRIP_CLOSE)
    node.spin_for(1.0)
    save("dropped_below")
    r = model_pose("gurdy")
    set_pose("gurdy", r[0] + 0.3 * math.cos(r[5] + math.pi / 2), r[1] + 0.3 * math.sin(r[5] + math.pi / 2), r[2], r[5])
    node.spin_for(2.0)
    save("empty")
    node.gripper(GRIP_OPEN)
    return res


def one_try(node, sampler, obj, name, mode, k, base_z, servo=False, carry_step=None, walk_out=None, out_dir=None):
    a, robot = T.load()
    off = MODE_OFFSETS[mode][k % 5]
    rec = {"class": obj["class"], "mode": mode, "try": k, "offset": [round(v, 4) for v in off]}
    node.gripper(GRIP_OPEN)
    rec["fold"] = node.arm([a.poses["folded"]], 2.0)
    obj_yaw = float(obj.get("yaws", [0.0] * 5)[k % len(obj.get("yaws", [0.0]))])   # deg, the dev file's per-try yaw
    set_pose(name, obj["x"], obj["y"], 0.0, math.radians(obj_yaw))
    rec["object_yaw_deg"] = obj_yaw
    pl = T.place(obj, estimate_offset=off)
    rec["placement"] = {k2: (round(v, 4) if isinstance(v, float) else v) for k2, v in pl.items()}
    set_pose("gurdy", pl["x"], pl["y"], base_z, pl["yaw"])
    node.spin_for(2.0)
    rp = model_pose("gurdy")
    rec["robot_pose_after_teleport"] = [round(v, 4) for v in rp] if rp else None
    if rp is None or rp[2] < 0.5 * base_z or abs(rp[3]) > 0.5 or abs(rp[4]) > 0.5:
        rec["outcome"] = "error"
        rec["detail"] = "robot not standing after the teleport (fall?)"
        return rec, True
    op = model_pose(name)
    if op is None:
        rec["outcome"], rec["detail"] = "error", "object pose not readable before the grasp"
        return rec, False
    xy_rest, z_rest = (op[0], op[1]), op[2]
    aim = T.zone(obj["class"])
    if servo:                                             # S5b: re-locate with the wrist camera, step the body
        from skyfetch_core import servo as SV
        rec["view"] = node.arm([SV.view_q(obj["class"])], 2.0)
        node.spin_for(1.0)
        t_s = node.sim
        try:
            sres = SV.run(ServoRig(node, base_z), obj["class"], prior_xy=aim)
        except Exception as e:                            # noqa: BLE001 - recorded, the try is an error
            rec["outcome"], rec["detail"] = "error", f"servo: {e!r}"
            return rec, False
        rec["servo"] = {"ok": sres.ok, "code": sres.code, "steps": sres.steps,
                        "residual": None if sres.residual is None else round(sres.residual, 4),
                        "est_xy": None if sres.obs is None or sres.obs.xy is None else [round(v, 4) for v in sres.obs.xy],
                        "sim_s": round(node.sim - t_s, 1), "log": sres.log}
        rp = model_pose("gurdy")
        op = model_pose(name)
        if rp and op:
            tb = T.world_to_base((rp[0], rp[1], rp[5]), (op[0], op[1]))
            rec["servo"]["true_xy"] = [round(v, 4) for v in tb]
            if sres.obs is not None and sres.obs.xy is not None:
                rec["servo"]["est_err_m"] = round(math.hypot(sres.obs.xy[0] - tb[0], sres.obs.xy[1] - tb[1]), 4)
            pl = {"x": rp[0], "y": rp[1], "yaw": rp[5]}
        if not sres.ok:
            rec["outcome"], rec["detail"] = "error", f"servo {sres.code}"
            node.arm([a.poses["folded"]], 2.0)
            return rec, False
        aim = tuple(sres.obs.xy)
    roll = 0.0
    if os.environ.get("UGV_WRIST_YAW") == "true" and obj["class"] == "mini_toolbox":   # flag ugv_wrist_yaw
        from skyfetch_core import toolbox_yaw as TY
        dec = wrist_yaw_with_review(node, base_z, obj["class"], aim,
                                    save=os.path.join(out_dir, f"{obj['class']}_{mode}{k}_yaw") if out_dir else None)
        rec["wrist_yaw"] = {k2: v for k2, v in dec.items()}
        rp2, op2 = model_pose("gurdy"), model_pose(name)
        if rp2 and op2 and dec.get("yaw_est") and dec["yaw_est"].get("yaw") is not None:
            true_base = (op2[5] - rp2[5]) % math.pi            # handle axis in base_link (period 180 deg)
            rec["wrist_yaw"]["true_base"] = round(true_base, 4)
            rec["wrist_yaw"]["err_deg"] = round(math.degrees(TY.circ_err(dec["yaw_est"]["yaw"], true_base, math.pi)), 2)
            f1 = (dec.get("first") or {}).get("yaw_est") or {}
            if f1.get("yaw") is not None:
                rec["wrist_yaw"]["first_err_deg"] = round(math.degrees(TY.circ_err(f1["yaw"], true_base, math.pi)), 2)
        if not dec["ok"]:
            rec["outcome"], rec["detail"] = "error", f"refused: {dec['why']}"
            node.arm([a.poses["folded"]], 2.0)
            return rec, False
        roll = dec["roll"]
    p = T.plan(obj["class"], aim, roll=roll)
    if not p["ok"]:
        rec["outcome"], rec["detail"] = "error", f"no top-down plan at {aim}: {p['reason']}"
        node.arm([a.poses["folded"]], 2.0)
        return rec, False
    wps, ig = p["waypoints"], p["i_grasp"]
    rec["pre"] = node.arm([wps[0]], 2.0)
    rec["descend"] = node.arm(wps[1:ig + 1], 0.4)
    op = model_pose(name)
    xy_close = (op[0], op[1]) if op else None
    node.gripper(GRIP_CLOSE)
    node.spin_for(1.0)
    sampler.rows, sampler.on = [], True
    t_lift = node.sim
    rec["lift"] = node.arm(wps[ig + 1:], 0.4)
    t_hold = node.sim
    node.spin_for(T.HOLD_S)
    sampler.on = False
    fingers = [node.js.get(f) for f in FINGERS]
    lift_z = [r[1][2] for r in sampler.rows if r[0] < t_hold]
    hold_z = [r[1][2] for r in sampler.rows if r[0] >= t_hold]
    res = T.classify(z_rest, lift_z, hold_z, xy_rest, xy_close, fingers_hold=fingers, cls=obj["class"])
    rec.update(res.to_dict())
    rec["fingers_hold"] = [None if f is None else round(f, 4) for f in fingers]
    rec["samples"] = {"lift": len(lift_z), "hold": len(hold_z)}
    rec["true_obj_in_base_at_close"] = None if xy_close is None else \
        [round(v, 4) for v in T.world_to_base((pl["x"], pl["y"], pl["yaw"]), xy_close)]
    if walk_out is not None and rec["outcome"] == "success":
        rec["walk_probe"] = walk_probe(node, name, base_z, walk_out, f"{obj['class']}_{mode}{k}", wps, ig)
        node.arm([a.poses["folded"]], 2.0)
        rec["sim_s"] = round(node.sim - t_lift, 1)
        return rec, False
    if carry_step is not None and rec["outcome"] == "success":
        rec["carry"] = carry(node, name, base_z, carry_step)
        node.arm(list(reversed(wps[ig:-1])), 0.4)          # put down (S5c put-down motion)
        node.spin_for(0.5)
    node.gripper(GRIP_OPEN)
    node.spin_for(1.0)
    node.arm([a.poses["folded"]], 2.0)
    rec["sim_s"] = round(node.sim - t_lift, 1)
    return rec, False


def main():
    out, n = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 5
    modes = (sys.argv[3] if len(sys.argv) > 3 else "A,B").split(",")
    servo = len(sys.argv) > 4 and sys.argv[4] in ("servo", "probe", "walk")
    walk = sys.argv[4:5] == ["walk"]
    probe = [float(v) for v in os.environ.get("PROBE_STEPS", "").split(",") if v] if sys.argv[4:5] == ["probe"] else []
    dev = yaml.safe_load(open(os.environ.get("DEV", "/home/ubuntu/skyfetch/tests/dev/s5a_dev_v1.yaml")))
    if probe:
        dev["objects"] = [o for o in dev["objects"] if o["class"] == "can"]
    sys.path.insert(0, "/home/ubuntu/skyfetch/third_party/gurdy_core")
    from gurdy_core.robot import load_robot
    base_z = load_robot("/home/ubuntu/skyfetch/ros2_ws/src/gurdy_description/config/robot.yaml").stance["body_height"] + 0.005
    rclpy.init()
    node = Rig()
    node.ac.wait_for_server(timeout_sec=60)
    node.spin_for(1.0)
    rows, stop = [], False
    rtf0 = (time.time(), node.sim)
    with open(os.path.join(out, "tries.jsonl"), "w") as fh:
        for obj in dev["objects"]:
            name = f"obj_{obj['class']}_{obj['color']}"
            sdf = f"/home/ubuntu/skyfetch/sim/models/objects/small_{obj['class']}_{obj['color']}/model.sdf"
            gz("service", "-s", f"/world/{WORLD}/create", "--reqtype", "gz.msgs.EntityFactory", "--reptype",
               "gz.msgs.Boolean", "--timeout", "10000", "--req",
               f'sdf_filename: "{sdf}" name: "{name}" pose: {{position: {{x: {obj["x"]}, y: {obj["y"]}, z: 0}}}}')
            node.spin_for(1.0)
            sampler = PoseSampler(node, name)
            for mode in modes:
                for k in range(len(probe) if probe else n):
                    rec, stop = one_try(node, sampler, obj, name, mode, k, base_z, servo=servo,
                                        carry_step=probe[k] if probe else None, walk_out=out if walk else None,
                                        out_dir=out)
                    rec["servo_on"] = servo
                    rows.append(rec)
                    fh.write(json.dumps(rec) + "\n")
                    fh.flush()
                    sv = rec.get("servo") or {}
                    print(json.dumps({**{x: rec.get(x) for x in ("class", "mode", "try", "outcome", "lifted", "sank", "knocked",
                                                                 "detail", "fingers_hold")},
                                      **({"servo": {x: sv.get(x) for x in ("code", "steps", "residual", "est_err_m")}} if sv else {}),
                                      **({"carry": {x: v for x, v in rec["carry"].items() if x != "rows"}} if rec.get("carry") else {}),
                                      **({"walk": {x: v for x, v in rec["walk_probe"]["walk"].items() if x != "rows"}} if rec.get("walk_probe") else {})}),
                          flush=True)
                    if stop:
                        break
                if stop:
                    break
            gz("service", "-s", f"/world/{WORLD}/remove", "--reqtype", "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean",
               "--timeout", "5000", "--req", f'name: "{name}", type: MODEL')
            if stop:
                break
    summ = {}
    for r in rows:
        s = summ.setdefault(f"{r['class']}/{r['mode']}", {"tries": 0})
        s["tries"] += 1
        s[r["outcome"]] = s.get(r["outcome"], 0) + 1
        s["knocked"] = s.get("knocked", 0) + int(bool(r.get("knocked")))
    rtf = round((node.sim - rtf0[1]) / (time.time() - rtf0[0]), 3)
    json.dump({"summary": summ, "stopped": stop, "rtf_mean": rtf}, open(os.path.join(out, "summary.json"), "w"), indent=1)
    print("SUMMARY " + json.dumps({"summary": summ, "stopped": stop, "rtf_mean": rtf}))
    rclpy.shutdown()


if __name__ == "__main__":
    main()
