"""S4 offline detection study (user 2026-12-21): every saved rig frame (results/s4/rig2_*/frames/*.npz, dev objects
only) through det_v32_s, full frame and 2x2 tiled, at confidence 0.35 (baseline) / 0.25 / 0.15, scored per camera
height against ground truth with skyfetch_core.s4_eval. The model runs once per frame and mode at conf 0.10; higher
thresholds are filters of that (equivalent: a box suppressed by a stronger one stays suppressed).
Run in the container (same onnxruntime as the flight code): python3 scripts/s4_offline.py <rig dir>
"""
import glob
import json
import os
import sys
import time

import numpy as np
import yaml

from skyfetch_core import grid as G
from skyfetch_core import perception
from skyfetch_core import s4_eval as E
from skyfetch_core import tiling as T
from skyfetch_core.camera import Camera
from skyfetch_core.config import load_yaml
from skyfetch_core.detector import OnnxDetector

THRESH = (0.35, 0.25, 0.15)


def main():
    rig = sys.argv[1]
    c = load_yaml("mission.yaml")["camera"]
    cam = Camera(c["width"], c["height"], c["hfov_rad"], c["pitch_down_rad"], c["range_m"], tuple(c["mount_xyz"]))
    objs = E.objects(yaml.safe_load(open("tests/dev/s4_dev_v1.yaml"))["objects"])
    truth = G.truth_grid()
    det = OnnxDetector(conf=0.10)
    recs = {}                                   # (height, mode, thr) -> [frame records]
    ms = {"full": [], "tiled": []}
    files = sorted(glob.glob(os.path.join(rig, "frames", "*.npz")))
    for i, f in enumerate(files):
        z = np.load(f)
        rgb, depth, pos, yaw = z["rgb"], z["depth"], tuple(float(v) for v in z["pos"]), float(z["yaw"])
        vis = E.visible(cam, objs, pos, yaw, truth)
        t0 = time.perf_counter()
        full = det(rgb)
        t1 = time.perf_counter()
        tiled = T.detect_tiled(det, rgb)
        t2 = time.perf_counter()
        ms["full"].append(1000 * (t1 - t0))
        ms["tiled"].append(1000 * (t2 - t1) + 1000 * (t1 - t0))
        h = f"{pos[2]:.1f}"
        for mode, dets in (("full", full), ("tiled", tiled)):
            for thr in THRESH:
                rows = perception.frame_detections(rgb, depth, T.above(dets, thr))
                recs.setdefault((h, mode, thr), []).append(E.score_frame(cam, objs, vis, rows, pos, yaw))
        if i % 50 == 0:
            print(f"{i}/{len(files)}", flush=True)
    out = {}
    for (h, mode, thr), r in sorted(recs.items()):
        s = E.summary(r)
        small_fp = sum(v for k, v in s["false_pos_by_class"].items() if k in ("can", "small_box", "mini_cone",
                                                                              "mini_extinguisher", "mini_toolbox"))
        s["small_false_pos_per_frame"] = round(small_fp / s["frames"], 4)
        out[f"h{h}_{mode}_c{thr}"] = s
    for k in ms:
        v = sorted(ms[k])
        out[f"ms_{k}"] = {"n": len(v), "median": round(v[len(v) // 2], 1), "p95": round(v[int(0.95 * len(v))], 1)}
    json.dump(out, open(os.path.join(rig, "offline.json"), "w"), indent=1)
    print("DONE", len(files), "frames")


if __name__ == "__main__":
    main()
