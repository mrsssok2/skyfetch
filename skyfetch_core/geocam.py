"""Geometric camera (no rendering, no YOLO): shared by the mock and the S3 Gazebo node (user 2026-12-21).

An object is "seen" when its point (x, y, h) projects into the image from the camera pose, the straight line from
the drone to the object crosses no wall cell, and a 90 % detection draw succeeds; the pixel gets 1 px and the depth
2 cm Gaussian noise. The caller passes the TRUE camera pose (what physically looks at the object); the mission then
locates the target with its own (PX4) pose. Moved from skyfetch_mock/sim.py, same draws in the same order.
"""
from __future__ import annotations

from skyfetch_core import grid as G

# height (m) of the point the camera sees on each small object (its centre); one table for the mock and the node
POINT_H = {"can": 0.06, "small_box": 0.025, "mini_cone": 0.05, "mini_extinguisher": 0.05, "mini_toolbox": 0.04}


def detect(cam, obj: dict, pos, yaw: float, truth: G.Grid, truth_occ, rng, h: float):
    """-> (u, v, depth) or None."""
    pr = cam.project((obj["x"], obj["y"], h), pos, yaw)
    if pr is None or not G.line_clear(truth, truth_occ, (pos[0], pos[1]), (obj["x"], obj["y"])):
        return None
    if rng.random() > 0.9:
        return None
    u, v, d = pr
    u += rng.gauss(0, 1.0)
    v += rng.gauss(0, 1.0)
    d += rng.gauss(0, 0.02)
    if 0 <= u < cam.width and 0 <= v < cam.height:
        return u, v, d
    return None


class TargetWatch:
    """One real target for the geometric camera in a Gazebo run: feeds detections to the mission and records when
    and where it was seen (the node passes the TRUE pose for the image, the PX4 pose is what the mission uses)."""

    def __init__(self, obj: dict, h: float, truth: G.Grid, rng):
        self.obj, self.h, self.truth, self.rng = obj, h, truth, rng
        self.occ = [v == G.OCC for v in truth.cells]
        self.n = 0
        self.first = None          # {"t", "drone_gt", "drone_px4", "estimate_xy"}

    def frame(self, t: float, mission, gt_pos, gt_yaw: float) -> bool:
        det = detect(mission.cam, self.obj, gt_pos, gt_yaw, self.truth, self.occ, self.rng, self.h)
        if det is None:
            return False
        mission.on_detection(self.obj["class"], self.obj.get("color"), *det)
        self.n += 1
        if self.first is None:
            st = mission.f.state()
            est = mission.cam.backproject(det[0], det[1], det[2], (st.x, st.y, st.z), mission.f.heading_enu())
            self.first = {"t": round(t, 2), "drone_gt": [round(v, 3) for v in gt_pos],
                          "drone_px4": [round(st.x, 3), round(st.y, 3), round(st.z, 3)],
                          "estimate_xy": None if est is None else [round(est[0], 3), round(est[1], 3)]}
        return True

    def summary(self, mission) -> dict:
        tr = mission.target
        est = None if tr is None else [round(v, 3) for v in tr.mean[:2]]
        true = [self.obj["x"], self.obj["y"]]
        conf = [e[0] for e in mission.events if e[1] == "target_confirmed"]
        return {"true_xy": true, "estimate_xy": est,
                "error_m": None if est is None else round(((est[0] - true[0]) ** 2 + (est[1] - true[1]) ** 2) ** 0.5, 3),
                "first_seen": self.first, "confirmed_t": conf[0] if conf else None, "detections": self.n,
                "result": mission.result}
