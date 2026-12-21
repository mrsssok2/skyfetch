"""S4a measurement rig node (runs in the container; S4 plan A7, user-approved 2026-12-21).

Moves the camera-only rig (sim/models/skyfetch_cam_rig) through skyfetch_core.s4_eval.viewpoints() with gz set_pose,
takes the first RGB + depth pair rendered after each move, runs det_v32_s (skyfetch_core.detector) + colour + box
depth (skyfetch_core.perception), scores the frame against ground truth (s4_eval) and writes:
  <out>/frames.jsonl   one record per viewpoint (pose, visible objects, detections, score)
  <out>/samples/*.ppm  a few frames with detections (for the report)
  <out>/summary.json   s4_eval.summary + detector timing
Ground truth = the spawned objects' true poses (tests/dev/s4_dev_v1.yaml, positions chosen by the user).
"""
import argparse
import json
import math
import os
import subprocess
import time

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image

from skyfetch_core import grid as G
from skyfetch_core import perception
from skyfetch_core import s4_eval as E
from skyfetch_core.camera import Camera
from skyfetch_core.config import load_yaml
from skyfetch_core.detector import OnnxDetector


def ppm(path, rgb):
    h, w = rgb.shape[:2]
    with open(path, "wb") as f:
        f.write(f"P6 {w} {h} 255\n".encode() + np.ascontiguousarray(rgb, np.uint8).tobytes())


class Rig(Node):
    def __init__(self):
        super().__init__("s4a_rig", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.img = self.depth = None
        self.clock = None
        self.create_subscription(Image, "/uav/camera/image", self.on_img, 2)
        self.create_subscription(Image, "/uav/camera/depth_image", self.on_depth, 2)
        self.create_subscription(Clock, "/clock", self.on_clock, 10)

    def on_img(self, m):
        self.img = (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                    perception.image_rgb(m.height, m.width, m.step, m.encoding, m.data))

    def on_depth(self, m):
        self.depth = (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                      perception.image_depth(m.height, m.width, m.step, m.encoding, m.data))

    def on_clock(self, m):
        self.clock = m.clock.sec + m.clock.nanosec * 1e-9

    def spin_until(self, cond, timeout_s):
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            if cond():
                return True
        return False


def set_pose(world, name, x, y, z, yaw):
    q = f"orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2):.9f}, w: {math.cos(yaw / 2):.9f}}}"
    req = f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, {q}'
    r = subprocess.run(["gz", "service", "-s", f"/world/{world}/set_pose", "--reqtype", "gz.msgs.Pose",
                        "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req],
                       capture_output=True, text=True)
    return "data: true" in r.stdout


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--objects", default="tests/dev/s4_dev_v1.yaml")
    ap.add_argument("--world", default="skyfetch_lab")
    ap.add_argument("--rig", default="skyfetch_cam_rig")
    ap.add_argument("--n-random", type=int, default=40)
    ap.add_argument("--settle-s", type=float, default=0.25)
    ap.add_argument("--heights", default="1.0", help="drone body heights, comma separated (S4 offline study: 1.0,0.8)")
    ap.add_argument("--save-frames", action="store_true", help="save every RGB + depth frame (frames/*.npz)")
    args = ap.parse_args()
    os.makedirs(os.path.join(args.out, "samples"), exist_ok=True)
    if args.save_frames:
        os.makedirs(os.path.join(args.out, "frames"), exist_ok=True)
    c = load_yaml("mission.yaml")["camera"]
    cam = Camera(c["width"], c["height"], c["hfov_rad"], c["pitch_down_rad"], c["range_m"], tuple(c["mount_xyz"]))
    objs = E.objects(yaml.safe_load(open(args.objects))["objects"])
    truth = G.truth_grid()
    base = E.viewpoints(objs, truth, cam, n_random=args.n_random, seed=1)
    vps = []
    for zh in [float(z) for z in args.heights.split(",")]:
        vps += [dict(v, pos=(v["pos"][0], v["pos"][1], zh)) for v in base]
    det = OnnxDetector()
    rclpy.init()
    node = Rig()
    if not node.spin_until(lambda: node.img is not None and node.clock is not None, 60):
        print("no camera image / clock"); return 2
    recs, ms, n_samples, failed = [], [], 0, 0
    # idle RTF (rig not moving): separates "the sim is slow" from "set_pose / the loop is slow" (run 1: RTF 0.065)
    i0 = (time.time(), node.clock)
    node.spin_until(lambda: False, 10.0)
    idle_rtf = round((node.clock - i0[1]) / (time.time() - i0[0]), 3)
    print(f"idle RTF {idle_rtf}", flush=True)
    rtf0 = (time.time(), node.clock)
    with open(os.path.join(args.out, "frames.jsonl"), "w") as fh:
        for k, vp in enumerate(vps):
            (x, y, z), yaw = vp["pos"], vp["yaw"]
            if not set_pose(args.world, args.rig, x, y, z, yaw):
                failed += 1
                continue
            node.spin_until(lambda: node.clock is not None, 2)
            t_set = node.clock
            ok = node.spin_until(lambda: node.img is not None and node.depth is not None
                                 and node.img[0] >= t_set + args.settle_s and abs(node.depth[0] - node.img[0]) < 1e-3, 10)
            if not ok:
                failed += 1
                continue
            rgb, depth = node.img[1], node.depth[1]
            t0 = time.perf_counter()
            dets = det(rgb)
            ms.append(1000 * (time.perf_counter() - t0))
            rows = perception.frame_detections(rgb, depth, dets)
            if args.save_frames:
                np.savez_compressed(os.path.join(args.out, "frames", f"k{k:04d}.npz"), rgb=rgb, depth=depth,
                                    pos=np.array([x, y, z]), yaw=np.array(yaw), aim=np.array(-1 if vp["aim"] is None else vp["aim"]))
            vis = E.visible(cam, objs, (x, y, z), yaw, truth)
            sc = E.score_frame(cam, objs, vis, rows, (x, y, z), yaw)
            recs.append(sc)
            fh.write(json.dumps({"k": k, "pos": [x, y, z], "yaw": yaw, "aim": vp["aim"], "dist": vp["dist"],
                                 "t_img": node.img[0], "visible": [[o["class"], o.get("color"), round(u, 1), round(v, 1)]
                                                                   for o, (u, v, _d) in vis],
                                 "dets": [{kk: (list(vv) if isinstance(vv, tuple) else vv) for kk, vv in r.items()}
                                          for r in rows], "score": sc}) + "\n")
            if (rows or vis) and n_samples < 24 and k % 7 == 0:
                ppm(os.path.join(args.out, "samples", f"k{k:04d}.ppm"), rgb)
                n_samples += 1
            if k % 25 == 0:
                print(f"{k}/{len(vps)} frames, last: {len(vis)} visible, {len(rows)} detections", flush=True)
    s = E.summary(recs)
    ms.sort()
    s["detector_ms"] = {"n": len(ms), "median": round(ms[len(ms) // 2], 1) if ms else None,
                        "p95": round(ms[int(0.95 * len(ms))], 1) if ms else None}
    node.spin_until(lambda: True, 0.2)
    s["rtf_mean"] = round((node.clock - rtf0[1]) / (time.time() - rtf0[0]), 3)
    s["rtf_idle"] = idle_rtf
    s["heights"] = args.heights
    s["viewpoints"] = len(vps)
    s["viewpoints_failed"] = failed
    json.dump(s, open(os.path.join(args.out, "summary.json"), "w"), indent=1)
    print("SUMMARY " + json.dumps(s))
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
