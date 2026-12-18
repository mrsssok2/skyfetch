"""scripts/gpu_lock.sh must stay byte-identical to the shared copy (CLAUDE.md rule 3) and work on a private lock."""
import hashlib
import os
import subprocess
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "gpu_lock.sh"
PINNED_SHA256 = "26fc41789c968e7a0d72b624e1508f8c50bbf4312ae8819c18f7c34ee8f045eb"   # GPU_LOCK_VERSION=2
REFERENCES = [Path.home() / "projects" / p for p in ("gurdy3", "gurdy4")]


def test_pinned_hash_and_version():
    data = SCRIPT.read_bytes()
    assert hashlib.sha256(data).hexdigest() == PINNED_SHA256
    assert b"GPU_LOCK_VERSION=2" in data
    assert os.access(SCRIPT, os.X_OK)


@pytest.mark.parametrize("repo", REFERENCES, ids=lambda p: p.name)
def test_identical_to_reference_projects(repo):
    """Read-only `git show` of the committed copy in the other projects (skipped where they are absent, e.g. CI)."""
    if not (repo / ".git").exists():
        pytest.skip(f"{repo} not on this machine")
    other = subprocess.run(["git", "-C", str(repo), "show", "HEAD:scripts/gpu_lock.sh"], capture_output=True, check=True).stdout
    assert other == SCRIPT.read_bytes(), f"{repo.name} has a different gpu_lock.sh: sync all copies (new version)"


def _status(env):
    return subprocess.run(["bash", str(SCRIPT), "status"], env=env, capture_output=True, text=True, check=True).stdout


def test_acquire_and_auto_release_on_private_lock():
    env = dict(os.environ)
    assert env["GPU_LOCK"] != str(Path.home() / "projects" / ".gpu_lock")   # conftest: never the real lock
    assert _status(env).startswith("free")
    p = subprocess.Popen(["bash", "-c", f'source "{SCRIPT}" && gpu_lock_acquire skyfetch:test && sleep 3'], env=env,
                         stderr=subprocess.PIPE, text=True)
    try:
        deadline = time.time() + 5
        while time.time() < deadline and "held by skyfetch:test" not in _status(env):
            time.sleep(0.1)
        assert "held by skyfetch:test" in _status(env)
    finally:
        p.wait(timeout=10)
    deadline = time.time() + 5                       # holder notices the owner's exit within ~1 s
    while time.time() < deadline and not _status(env).startswith("free"):
        time.sleep(0.2)
    assert _status(env).startswith("free")
