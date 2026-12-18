"""Repo rules checkable offline: weights never committed, provenance hashes, no secrets, no ultralytics at runtime."""
import hashlib
import re
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
DETECTOR = ROOT / "models" / "detector" / "det_v32_s.onnx"


def _git(*args) -> subprocess.CompletedProcess:
    return subprocess.run(["git", "-C", str(ROOT), *args], capture_output=True, text=True)


def test_no_weights_tracked():
    tracked = _git("ls-files").stdout.split()
    assert not [f for f in tracked if f.endswith((".onnx", ".pt", ".engine"))]


def test_detector_is_git_ignored():
    assert _git("check-ignore", "-q", "models/detector/det_v32_s.onnx").returncode == 0


def test_provenance_hashes_match_local_files():
    text = (ROOT / "docs" / "provenance.md").read_text()
    rows = re.findall(r"^\| `([^`]+)` \|.*?`([0-9a-f]{64})`", text, flags=re.M)
    assert rows, "no hashed rows in provenance.md"
    for rel, digest in rows:
        p = ROOT / rel
        if not p.exists():
            if rel.endswith(".onnx"):
                continue          # weights are local-only (not in a clean checkout / CI)
            pytest.fail(f"{rel} listed in provenance.md but missing")
        assert hashlib.sha256(p.read_bytes()).hexdigest() == digest, f"{rel} differs from its provenance hash"


def test_no_env_file_tracked():
    tracked = _git("ls-files").stdout.split()
    assert ".env" not in tracked and not [f for f in tracked if f.endswith(".key")]


def test_no_ultralytics_in_code():
    """Detector runs through onnxruntime + our own decoder (user decision 2026-12-18)."""
    pat = re.compile(r"^\s*(import ultralytics|from ultralytics)", re.M)
    for p in ROOT.rglob("*.py"):
        if ".venv" in p.parts:
            continue
        assert not pat.search(p.read_text(errors="ignore")), p
