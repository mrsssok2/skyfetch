"""One camera frame -> detections for the mission (S4 A3, flag yolo_detector; user-approved S4 plan 2026-12-21).

For every detector box: the colour (skyfetch_core.colour, small objects only), the box centre (u, v) and the median
depth of the valid depth pixels in the central part of the box (None when there is none: the mission then falls back
to the floor plane). Pure numpy; the detector is passed in (skyfetch_core.detector.OnnxDetector in the node).
"""
from __future__ import annotations

import math

import numpy as np

from skyfetch_core import colour
from skyfetch_core import world_spec as W

CORE = 0.5            # depth from the central half of the box (edges see the floor behind small objects)


def box_depth(depth: np.ndarray, box, near: float = 0.1, far: float = 4.0):
    x1, y1, x2, y2 = box
    cx, cy, hw, hh = (x1 + x2) / 2, (y1 + y2) / 2, (x2 - x1) * CORE / 2, (y2 - y1) * CORE / 2
    h, w = depth.shape[:2]
    a, b = int(max(0, np.floor(cy - hh))), int(min(h, np.ceil(cy + hh)))
    c, d = int(max(0, np.floor(cx - hw))), int(min(w, np.ceil(cx + hw)))
    z = depth[a:max(b, a + 1), c:max(d, c + 1)].astype(np.float64).ravel()
    z = z[np.isfinite(z) & (z >= near) & (z <= far)]
    return float(np.median(z)) if z.size else None


def frame_detections(rgb: np.ndarray, depth: np.ndarray | None, dets: list, far: float = 4.0) -> list:
    out = []
    for d in dets:
        col = colour.classify(rgb, d.box, d.name)[0] if d.name in W.SMALL else None
        u, v = d.centre
        out.append({"name": d.name, "colour": col, "u": u, "v": v, "score": d.score, "box": d.box,
                    "depth": None if depth is None else box_depth(depth, d.box, far=far)})
    return out


def image_rgb(height: int, width: int, step: int, encoding: str, data) -> np.ndarray:
    """sensor_msgs/Image fields -> HxWx3 uint8 RGB (no cv_bridge). rgb8 / bgr8 / r8g8b8."""
    a = np.frombuffer(bytes(data), np.uint8).reshape(height, step)[:, :width * 3].reshape(height, width, 3)
    enc = encoding.lower()
    if enc in ("bgr8",):
        a = a[..., ::-1]
    elif enc not in ("rgb8", "r8g8b8"):
        raise ValueError(f"unsupported image encoding {encoding}")
    return np.ascontiguousarray(a)


def image_depth(height: int, width: int, step: int, encoding: str, data) -> np.ndarray:
    """sensor_msgs/Image 32FC1 -> HxW float32 metres."""
    if encoding.upper() != "32FC1":
        raise ValueError(f"unsupported depth encoding {encoding}")
    return np.frombuffer(bytes(data), np.uint8).reshape(height, step)[:, :width * 4].copy().view(np.float32).reshape(height, width)


class PoseHistory:
    """(t, x, y, z, yaw) of the drone (PX4 estimate), to place a detection at the time its image was taken."""

    def __init__(self, keep_s: float = 3.0):
        self.keep_s, self.rows = keep_s, []

    def add(self, t, x, y, z, yaw) -> None:
        self.rows.append((t, x, y, z, yaw))
        while self.rows and self.rows[0][0] < t - self.keep_s:
            self.rows.pop(0)

    def at(self, t: float, max_dt: float = 0.1):
        if not self.rows:
            return None
        r = min(self.rows, key=lambda q: abs(q[0] - t))
        return r[1:] if abs(r[0] - t) <= max_dt else None


class YawHistory:
    """(t, yaw) of the external-vision heading (the odometry stream ev_bridge sends PX4), interpolated on the
    shortest arc at an image timestamp (flag vision_heading_detections, INC-2026-12-21-11)."""

    def __init__(self, keep_s: float = 3.0):
        self.keep_s, self.rows = keep_s, []

    def add(self, t, yaw) -> None:
        if self.rows and t <= self.rows[-1][0]:
            return
        self.rows.append((t, yaw))
        while self.rows and self.rows[0][0] < t - self.keep_s:
            self.rows.pop(0)

    def at(self, t: float, max_dt: float = 0.05):
        if not self.rows:
            return None
        import bisect
        i = bisect.bisect_left([r[0] for r in self.rows], t)
        if 0 < i < len(self.rows):
            (t0, y0), (t1, y1) = self.rows[i - 1], self.rows[i]
            if t1 - t0 <= 2 * max_dt:
                d = (y1 - y0 + math.pi) % (2 * math.pi) - math.pi
                y = y0 + d * (t - t0) / (t1 - t0)
                return (y + math.pi) % (2 * math.pi) - math.pi
        r = min(self.rows, key=lambda q: abs(q[0] - t))
        return r[1] if abs(r[0] - t) <= max_dt else None


def detection_pose(px4_pose, vision_yaw, use_vision_heading: bool):
    """(x, y, z, yaw) to place a detection: PX4's position with the vision heading at the image time (flag on;
    None when no vision heading is known then: skip the frame), else PX4's pose unchanged."""
    if not use_vision_heading:
        return px4_pose
    if px4_pose is None or vision_yaw is None:
        return None
    return tuple(px4_pose[:3]) + (vision_yaw,)


NO_INFERENCE_STATES = ("RETURN", "LAND_APPROACH", "LANDING", "AVOID_THEN_LAND", "DONE")


def detector_active(state: str, overrides: dict | None) -> bool:
    """Flag detector_stop_on_return: no inference once the mission returns / lands (IMU-gap fix, results 5.16)."""
    return not ((overrides or {}).get("detector_stop_on_return") and state in NO_INFERENCE_STATES)


def detector_threads(overrides: dict | None) -> int:
    """onnxruntime intra-op threads: 1 with flag detector_low_priority (inference then runs in the niced worker thread),
    else the detector default 2."""
    return 1 if (overrides or {}).get("detector_low_priority") else 2


class DetectorWorker:
    """Runs the detector in its own thread so the control loop never waits for it (INC-2026-12-21-03: tiled inference took
    up to 1.17 s inside the node's control thread; the offboard setpoint stream had gaps up to 0.896 s against PX4's
    1.0 s COM_OF_LOSS_T). submit() never blocks and keeps only the newest pending frame; poll() returns finished frames
    {t, pose, rows, ms} for the caller's thread (the mission is only touched there)."""

    def __init__(self, detector, nice: int | None = None, skip: bool = False, sink=None):
        """nice: flag detector_low_priority (the inference thread lowers its OWN priority by this; Linux per-thread
        nice). skip: DIAGNOSTIC switch diag_skip_inference (frames flow, the detector is never called).
        sink: flag demo_detector_frames (DEMO ONLY): called in this thread as sink(t, rgb, rows) after each frame."""
        import threading
        self.det = detector
        self.sink = sink
        self.nice, self.skip = nice, skip
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._pending = None
        self._done: list = []
        self._run = True
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()

    def submit(self, t, rgb, depth, pose) -> None:
        with self._lock:
            self._pending = (t, rgb, depth, pose)
        self._wake.set()

    def poll(self) -> list:
        with self._lock:
            out, self._done = self._done, []
        return out

    def stop(self) -> None:
        self._run = False
        self._wake.set()
        self._th.join(timeout=5)

    def _loop(self) -> None:
        import os
        import threading
        import time
        if self.nice:
            tid = threading.get_native_id()
            os.setpriority(os.PRIO_PROCESS, tid, min(19, os.getpriority(os.PRIO_PROCESS, tid) + self.nice))
        while self._run:
            self._wake.wait()
            with self._lock:
                job, self._pending = self._pending, None
                self._wake.clear()
            if job is None:
                continue
            t, rgb, depth, pose = job
            t0 = time.perf_counter()
            if self.skip:
                rows = []
            else:
                dets = self.det(rgb)
                rows = frame_detections(rgb, depth, dets)
            res = {"t": t, "pose": pose, "rows": rows, "ms": round(1000 * (time.perf_counter() - t0), 1),
                   "skipped": self.skip}
            if self.sink is not None:
                try:
                    self.sink(t, rgb, rows)
                except Exception:          # a demo writer never breaks detection
                    pass
            with self._lock:
                self._done.append(res)


class FrameSink:
    """flag demo_detector_frames (DEMO ONLY, README film): each detector input frame as <dir>/det_<t>.jpg + one jsonl
    line with the detector's own boxes. Never read by the mission."""

    def __init__(self, out_dir: str):
        from pathlib import Path
        self.dir = Path(out_dir)
        self.dir.mkdir(parents=True, exist_ok=True)
        self.log = open(self.dir / "detections.jsonl", "a", buffering=1)

    def __call__(self, t, rgb, rows) -> None:
        from PIL import Image
        name = f"det_{t:010.3f}.jpg"
        Image.fromarray(rgb).save(self.dir / name, quality=90)
        boxes = [{"box": [round(float(v), 1) for v in r["box"]], "name": r["name"], "colour": r["colour"],
                  "score": round(float(r["score"]), 3)} for r in rows]
        import json
        self.log.write(json.dumps({"t": round(float(t), 3), "file": name, "boxes": boxes}) + "\n")
