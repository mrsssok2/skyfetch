"""skyfetch_core.detector (det_v32_s runtime, copied from gurdy3 with provenance). Synthetic tensors; the real-model
checks run only when the git-ignored .onnx and onnxruntime are present."""
import subprocess
from pathlib import Path

import numpy as np
import pytest

from skyfetch_core import detector as D

ROOT = Path(__file__).resolve().parents[1]
NAMES = D.class_names()


def test_class_names_from_the_model_metadata():
    assert len(NAMES) == 12 and NAMES[7] == "small_box" and NAMES[8] == "mini_toolbox" and NAMES[9] == "can"
    assert NAMES[6] == "chair" and NAMES[11] == "mini_extinguisher" and NAMES[10] == "mini_cone"


def test_letterbox_320x240_into_256x320_pads_8px_and_does_not_resize():
    rgb = np.full((240, 320, 3), 200, np.uint8)
    img, s, pad = D.letterbox(rgb, (256, 320))
    assert img.shape == (256, 320, 3) and s == 1.0 and pad == (0, 8)
    assert (img[:8] == 114).all() and (img[-8:] == 114).all() and (img[8:248] == 200).all()


def _out(rows, nc=12, n=1680):
    p = np.zeros((1, 4 + nc, n), np.float32)
    for j, (cx, cy, w, h, c, sc) in enumerate(rows):
        p[0, :4, j] = (cx, cy, w, h)
        p[0, 4 + c, j] = sc
    return p


def test_decode_maps_back_to_image_pixels_and_runs_class_aware_nms():
    # two overlapping small_box boxes (one suppressed), one overlapping can box (other class: kept), one weak box
    out = _out([(100, 108, 20, 20, 7, 0.9), (101, 109, 20, 20, 7, 0.8), (100, 108, 20, 20, 9, 0.7),
                (200, 50, 10, 10, 8, 0.2)])
    dets = D.decode_yolo(out, 1.0, (0, 8), (240, 320), NAMES, conf_thr=0.35)
    assert sorted(d.name for d in dets) == ["can", "small_box"]
    sb = [d for d in dets if d.name == "small_box"][0]
    assert sb.score == pytest.approx(0.9) and sb.box == pytest.approx((90, 90, 110, 110))
    assert sb.centre == pytest.approx((100, 100))


def test_transposed_layout_and_bad_shape():
    out = _out([(160, 128, 30, 30, 0, 0.9)])
    assert len(D.decode_yolo(out[0].T, 1.0, (0, 8), (240, 320), NAMES)) == 1
    with pytest.raises(ValueError):
        D.decode_yolo(np.zeros((1, 10, 5)), 1.0, (0, 0), (240, 320), NAMES)


def test_no_training_library_and_model_never_committed():
    src = (ROOT / "skyfetch_core" / "detector.py").read_text()
    assert "import ultralytics" not in src and "from ultralytics" not in src
    # the repo-wide "no ultralytics import" rule is tests/test_repo_hygiene.py
    r = subprocess.run(["git", "-C", str(ROOT), "check-ignore", "models/detector/det_v32_s.onnx"], capture_output=True)
    assert r.returncode == 0
    tracked = subprocess.run(["git", "-C", str(ROOT), "ls-files", "models/detector"], capture_output=True, text=True)
    assert "det_v32_s.onnx" not in tracked.stdout


REAL = D.MODEL.exists()
try:
    import onnxruntime  # noqa: F401
except ImportError:
    REAL = False


@pytest.mark.skipif(not REAL, reason="det_v32_s.onnx or onnxruntime not present")
def test_real_model_runs_and_sees_nothing_in_a_blank_frame():
    det = D.OnnxDetector()
    assert det.hw == (256, 320) and det.names == NAMES
    assert det(np.full((240, 320, 3), 128, np.uint8)) == []
