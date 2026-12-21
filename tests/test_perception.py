"""S4 A3: real camera frames -> mission detections (flag yolo_detector, default off). Fake detector, synthetic depth."""
import math

import numpy as np
import pytest

from skyfetch_core import perception as P
from skyfetch_core.camera import Camera
from skyfetch_core.config import load_yaml
from skyfetch_core.detector import Detection

CFG = load_yaml("mission.yaml")
CC = CFG["camera"]


def _cam():
    return Camera(CC["width"], CC["height"], CC["hfov_rad"], CC["pitch_down_rad"], CC["range_m"],
                  tuple(CC["mount_xyz"]))


def test_mount_offset_matches_the_gazebo_camera_and_round_trips():
    cam = _cam()
    assert cam.mount == (0.12, 0.0, 0.05)
    pos, yaw = (2.0, 3.0, 1.0), 0.7
    c = cam.mounted(pos, yaw)
    assert c == pytest.approx((2.0 + 0.12 * math.cos(yaw), 3.0 + 0.12 * math.sin(yaw), 1.05))
    obj = (3.2, 4.0, 0.03)
    u, v, d = cam.project(obj, pos, yaw)
    back = cam.backproject(u, v, d, pos, yaw)
    assert back == pytest.approx(obj, abs=1e-9)


def test_frame_detections_colour_and_core_median_depth():
    rgb = np.full((240, 320, 3), 120, np.uint8)
    rgb[100:120, 150:170] = (153, 51, 217)                         # purple box
    depth = np.full((240, 320), np.inf, np.float32)
    depth[100:120, 150:170] = 1.50
    depth[100, 150] = 9.0                                          # an outlier at the box edge
    dets = [Detection(7, "small_box", 0.9, (148, 98, 172, 122)), Detection(6, "chair", 0.8, (10, 10, 60, 90))]
    out = P.frame_detections(rgb, depth, dets)
    sb = [o for o in out if o["name"] == "small_box"][0]
    assert sb["colour"] == "purple" and sb["depth"] == pytest.approx(1.5) and sb["u"] == pytest.approx(160)
    ch = [o for o in out if o["name"] == "chair"][0]
    assert ch["colour"] is None and ch["depth"] is None            # large object: no colour; no valid depth there


def test_mission_on_detection_uses_the_image_time_pose_and_the_mount():
    from skyfetch_core import frames
    from skyfetch_core import grid as G
    from skyfetch_core.flight import Flight
    from skyfetch_core.mission import Mission
    from skyfetch_core.px4_mock import Px4Mock
    from skyfetch_core.safety import SafetyFilter
    fl = Flight(Px4Mock(frames.enu_to_ned((5.0, 5.0, 1.0))), SafetyFilter(), CFG)
    m = Mission(fl, fl.safety, CFG, G.truth_grid())
    cam = m.cam
    img_pose = (2.0, 2.0, 1.0, 0.0)                                # where the drone was when the image was taken
    obj = (3.3, 2.1, 0.025)
    u, v, d = cam.project(obj, img_pose[:3], img_pose[3])
    m.on_detection("small_box", "purple", u, v, d, pose=img_pose)
    t = m.tracker.tracks[0]
    assert math.dist(t.mean[:2], obj[:2]) < 1e-6                   # not the current pose (5, 5)


def test_gazebo_camera_mount_and_pitch_match_the_config():
    import re
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    for m in ("x500_skyfetch_cam", "x500_skyfetch_lidar_cam", "skyfetch_cam_rig"):
        s = (root / "sim" / "models" / m / "model.sdf").read_text()
        pose = re.search(r'<link name="camera_link">\s*<pose relative_to="\w+">([^<]+)</pose>', s).group(1).split()
        x, y, z, _r, p, _y = map(float, pose)
        assert (x, y, z) == tuple(CC["mount_xyz"]) and p == CC["pitch_down_rad"], m
        assert "<width>320</width><height>240</height>" in s and f"<horizontal_fov>{CC['hfov_rad']}</horizontal_fov>" in s


def test_image_conversion_with_row_padding_and_pose_history():
    h, w = 2, 3
    rgb = np.arange(h * w * 3, dtype=np.uint8).reshape(h, w, 3)
    padded = np.zeros((h, w * 3 + 4), np.uint8)
    padded[:, :w * 3] = rgb.reshape(h, -1)
    assert (P.image_rgb(h, w, w * 3 + 4, "rgb8", padded.tobytes()) == rgb).all()
    assert (P.image_rgb(h, w, w * 3, "bgr8", rgb[..., ::-1].tobytes()) == rgb).all()
    dep = np.array([[1.5, 2.0, np.inf], [0.3, 0.4, 0.5]], np.float32)
    assert np.array_equal(P.image_depth(h, w, w * 4, "32FC1", dep.tobytes()), dep)
    ph = P.PoseHistory(keep_s=1.0)
    for k in range(30):
        ph.add(k * 0.05, k * 0.1, 0.0, 1.0, 0.0)
    assert ph.at(1.2)[0] == pytest.approx(2.4) and ph.at(0.1) is None     # older than keep_s: gone


def test_detector_worker_never_blocks_the_caller_and_keeps_only_the_newest_frame():
    """S4b (INC-2026-12-21-03): tiled det_v32_s took up to 1.17 s per frame in the node's control thread; the offboard
    setpoint stream had gaps up to 0.896 s (PX4 COM_OF_LOSS_T 1.0 s). The worker runs the detector in its own thread."""
    import threading
    import time
    calls = []
    release = threading.Event()

    def slow_detector(rgb):
        calls.append(int(rgb[0, 0, 0]))
        release.wait(2.0)
        return [Detection(7, "small_box", 0.9, (100, 100, 120, 120))]

    w = P.DetectorWorker(slow_detector)
    rgb = lambda k: np.full((240, 320, 3), k, np.uint8)        # noqa: E731
    depth = np.full((240, 320), 1.5, np.float32)
    t0 = time.perf_counter()
    w.submit(0.0, rgb(0), depth, (1.0, 1.0, 1.0, 0.0))
    assert time.perf_counter() - t0 < 0.05                    # never blocks
    w0 = time.time()
    while not calls and time.time() - w0 < 2.0:                # the worker is now busy on frame 0
        time.sleep(0.005)
    t0 = time.perf_counter()
    for k in range(1, 5):                                      # submitted while it is busy
        w.submit(float(k), rgb(k), depth, (1.0, 1.0, 1.0, 0.0))
    assert time.perf_counter() - t0 < 0.05                    # never blocks
    time.sleep(0.05)
    release.set()
    deadline = time.time() + 3
    out = []
    while time.time() < deadline and len(out) < 2:
        out += w.poll()
        time.sleep(0.01)
    w.stop()
    assert calls == [0, 4]                                     # frames 1-3 were replaced by the newest (4)
    assert [r["t"] for r in out] == [0.0, 4.0] and out[0]["pose"] == (1.0, 1.0, 1.0, 0.0)
    assert out[0]["rows"][0]["name"] == "small_box" and out[0]["ms"] >= 0
