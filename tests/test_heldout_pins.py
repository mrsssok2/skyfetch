"""Held-out suites (CLAUDE.md rule 1): every file in heldout/ is sha256-pinned, unchanged, and was added by a commit that
touched only heldout/. Messages name files and hashes only, never contents."""
import hashlib
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HELD = ROOT / "heldout"
PINS = HELD / "PINS.sha256"
NOT_SUITES = {"PINS.sha256", "README.md"}


def _pins() -> dict[str, str]:
    pins = {}
    for line in PINS.read_text().splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        digest, path = line.split(maxsplit=1)
        path = path.lstrip("*").strip()
        assert len(digest) == 64 and path.startswith("heldout/"), f"bad pin line for {path}"
        assert path not in pins, f"{path} pinned twice"
        pins[path] = digest
    return pins


def _git(*args) -> str:
    return subprocess.run(["git", "-C", str(ROOT), *args], capture_output=True, text=True, check=True).stdout


def test_every_suite_pinned_and_unchanged():
    pins = _pins()
    files = {f"heldout/{p.name}" for p in HELD.iterdir() if p.is_file() and p.name not in NOT_SUITES}
    assert files == set(pins), f"unpinned: {sorted(files - set(pins))}, missing: {sorted(set(pins) - files)}"
    for path, digest in pins.items():
        assert hashlib.sha256((ROOT / path).read_bytes()).hexdigest() == digest, f"{path} changed after pinning"


def test_suites_committed_alone():
    for path in _pins():
        added = _git("log", "--diff-filter=A", "--format=%H", "--", path).split()
        assert added, f"{path} is not committed"
        touched = _git("show", "--name-only", "--format=", added[-1]).split()
        outside = [t for t in touched if not t.startswith("heldout/")]
        assert not outside, f"{path} was added together with files outside heldout/: {outside}"
        assert len(_git("log", "--format=%H", "--", path).split()) == 1, f"{path} was edited after its commit"
