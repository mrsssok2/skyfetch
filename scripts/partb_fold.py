"""Part B step 10 (R13): repeat the arm fold and record why it aborts (runs in the container, hexapod spawned).

Cycles ready -> folded (arm.yaml poses, 2 s each, like gurdy3's spawn goal) N times through
/arm_controller/follow_joint_trajectory and records /joint_states. Per fold: result status + error string, each arm
joint's position error at the deadline (t_send + 2 s) and at the result, and the joint speeds in the 1 s goal_time
window (the controller aborts when the joints are not stopped (< stopped_velocity_tolerance 0.05 rad/s) by then).
"""
import json
import sys
import time

import rclpy
import yaml
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ARM = ["arm_yaw", "arm_shoulder", "arm_elbow", "arm_wrist_pitch", "arm_wrist_roll"]


class Rec(Node):
    def __init__(self):
        super().__init__("partb_fold", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.rows = []
        self.create_subscription(JointState, "/joint_states", self.on_js, 50)
        self.ac = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")

    def on_js(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        idx = {n: i for i, n in enumerate(m.name)}
        if all(j in idx for j in ARM):
            self.rows.append((t, [m.position[idx[j]] for j in ARM],
                              [m.velocity[idx[j]] if m.velocity else float("nan") for j in ARM]))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, fut, timeout):
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result() if fut.done() else None

    def go(self, q, sec=2):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = ARM
        p = JointTrajectoryPoint()
        p.positions = [float(v) for v in q]
        p.time_from_start.sec = sec
        g.trajectory.points = [p]
        t_send = self.now()
        h = self.wait(self.ac.send_goal_async(g), 20)
        if h is None or not h.accepted:
            return {"t_send": t_send, "status": "not accepted"}
        res = self.wait(h.get_result_async(), 60)
        t_res = self.now()
        st = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}.get(res.status, str(res.status)) if res else "no result"
        return {"t_send": round(t_send, 3), "t_result": round(t_res, 3), "status": st,
                "error_string": res.result.error_string if res else "", "error_code": res.result.error_code if res else None}


def at(rows, t):
    return min(rows, key=lambda r: abs(r[0] - t)) if rows else None


def main():
    out, n = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 3
    poses = yaml.safe_load(open("/home/ubuntu/skyfetch/ros2_ws/src/gurdy_description/config/arm.yaml"))["poses"]
    rclpy.init()
    node = Rec()
    node.ac.wait_for_server(timeout_sec=60)
    t0 = time.time()
    while time.time() - t0 < 3:
        rclpy.spin_once(node, timeout_sec=0.05)
    folds = []
    for i in range(n):
        r_ready = node.go(poses["ready"])
        r = node.go(poses["folded"])
        t1 = time.time()
        while time.time() - t1 < 1.5:
            rclpy.spin_once(node, timeout_sec=0.05)
        dl = r["t_send"] + 2.0
        row_dl = at(node.rows, dl)
        win = [x for x in node.rows if dl <= x[0] <= dl + 1.0]
        err_dl = [round(row_dl[1][k] - poses["folded"][k], 4) for k in range(5)] if row_dl else None
        row_end = at(node.rows, r.get("t_result", dl + 1))
        err_end = [round(row_end[1][k] - poses["folded"][k], 4) for k in range(5)] if row_end else None
        vmax = [round(max(abs(x[2][k]) for x in win), 4) for k in range(5)] if win else None
        settle = None
        for x in node.rows:
            if x[0] >= r["t_send"] and all(abs(v) < 0.05 for v in x[2]) and x[0] > r["t_send"] + 0.5:
                settle = round(x[0] - r["t_send"], 3)
                break
        folds.append({"i": i, "ready": r_ready["status"], **r, "err_at_deadline": err_dl, "err_at_result": err_end,
                      "max_speed_in_goal_time_window": vmax, "first_all_below_0.05_after_s": settle})
        print(json.dumps(folds[-1]), flush=True)
    json.dump({"joints": ARM, "folded": poses["folded"], "folds": folds,
               "trace": [(round(t, 3), [round(v, 4) for v in p], [round(v, 4) for v in vv]) for t, p, vv in node.rows]},
              open(out, "w"))
    rclpy.shutdown()


if __name__ == "__main__":
    main()
