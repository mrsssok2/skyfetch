"""IMU-gap fixes (user 2026-12-21; docs/results 5.16-5.17): PX4 SITL misses IMU samples while YOLO tiling runs on the
same host CPU. Two default-OFF flags + one DIAGNOSTIC switch:
  detector_low_priority  - the inference thread runs at nice +10 with 1 onnxruntime thread (runs in that thread);
  detector_stop_on_return - no inference once the mission returns / lands (the target is confirmed or the search is
                            over; pad/home detections are ignored anyway; people avoidance never relies on the detector);
  diag_skip_inference    - DIAGNOSTIC ONLY (run A): camera frames flow, the detector is never called."""
import os
import threading
import time

import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core import perception as P


def _wait(w, n=1, s=3.0):
    t0, out = time.time(), []
    while time.time() - t0 < s and len(out) < n:
        out += w.poll()
        time.sleep(0.01)
    return out


def test_flags_default_off():
    f = yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))
    for k in ("detector_low_priority", "detector_stop_on_return", "diag_skip_inference"):
        assert f[k] is False, k


def test_low_priority_worker_runs_inference_at_nice_plus_10_and_leaves_the_caller_alone():
    seen = {}

    def det(rgb):
        seen["nice"] = os.getpriority(os.PRIO_PROCESS, threading.get_native_id())
        return []
    base = os.getpriority(os.PRIO_PROCESS, threading.get_native_id())
    w = P.DetectorWorker(det, nice=10)
    w.submit(1.0, None, None, (0, 0, 1, 0))
    assert _wait(w)
    w.stop()
    assert seen["nice"] == min(19, base + 10)
    assert os.getpriority(os.PRIO_PROCESS, threading.get_native_id()) == base       # control thread unchanged


def test_default_worker_keeps_the_priority():
    seen = {}

    def det(rgb):
        seen["nice"] = os.getpriority(os.PRIO_PROCESS, threading.get_native_id())
        return []
    base = os.getpriority(os.PRIO_PROCESS, threading.get_native_id())
    w = P.DetectorWorker(det)
    w.submit(1.0, None, None, (0, 0, 1, 0))
    assert _wait(w)
    w.stop()
    assert seen["nice"] == base


def test_onnx_threads_follow_the_flag():
    assert P.detector_threads({"detector_low_priority": True}) == 1
    assert P.detector_threads({"detector_low_priority": False}) == 2
    assert P.detector_threads(None) == 2


def test_no_inference_once_returning_with_the_flag():
    on = {"detector_stop_on_return": True}
    for s in ("TAKEOFF", "EXPLORE_PLAN", "EXPLORE_GO", "EXPLORE_LOOK", "CONFIRM"):
        assert P.detector_active(s, on) and P.detector_active(s, None)
    for s in ("RETURN", "LAND_APPROACH", "LANDING", "AVOID_THEN_LAND", "DONE"):
        assert not P.detector_active(s, on), s
        assert P.detector_active(s, {"detector_stop_on_return": False}), s


def test_diagnostic_skip_never_calls_the_detector():
    calls = []
    w = P.DetectorWorker(lambda rgb: calls.append(1) or [], skip=True)
    w.submit(2.0, None, None, (0, 0, 1, 0))
    res = _wait(w)
    w.stop()
    assert res and res[0]["rows"] == [] and res[0]["skipped"] and calls == []
