import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


@pytest.fixture(autouse=True)
def _private_gpu_lock(tmp_path, monkeypatch):
    """Tests never touch the real shared lock ~/projects/.gpu_lock (gurdy3 INC-20261129-11)."""
    monkeypatch.setenv("GPU_LOCK", str(tmp_path / "gpu_lock"))
    monkeypatch.delenv("GPU_LOCK_OWNER_PID", raising=False)
    monkeypatch.delenv("GPU_LOCK_HOLDER_PID", raising=False)
