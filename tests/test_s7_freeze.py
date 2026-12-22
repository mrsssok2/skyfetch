"""S7 freeze check (user 2026-12-22): refuses on any change. Runs on a throw-away git repo copy of the frozen paths."""
import importlib.util
import shutil
import subprocess

import pytest

from skyfetch_core import REPO_ROOT

spec = importlib.util.spec_from_file_location("s7_freeze", REPO_ROOT / "scripts" / "s7_freeze.py")
FZ = importlib.util.module_from_spec(spec)
spec.loader.exec_module(FZ)
IMG = "sha256:test"


@pytest.fixture()
def repo(tmp_path, monkeypatch):
    monkeypatch.setattr(FZ, "TREES", ["sim/models"])
    for f in FZ.FILES + ["sim/models/a/model.sdf"]:
        p = tmp_path / f
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(f"content of {f}\n")
    (tmp_path / ".gitignore").write_text("models/\n")
    g = lambda *a: subprocess.run(["git", "-C", str(tmp_path), *a], check=True, capture_output=True)  # noqa: E731
    g("init", "-q")
    g("-c", "user.email=t@t", "-c", "user.name=t", "add", "-A")
    g("-c", "user.email=t@t", "-c", "user.name=t", "commit", "-qm", "base")
    return tmp_path, g


def commit_freeze(root, g):
    FZ.write(root, "test decision", image=IMG)
    g("-c", "user.email=t@t", "-c", "user.name=t", "add", "-A")
    g("-c", "user.email=t@t", "-c", "user.name=t", "commit", "-qm", "freeze")


def test_check_without_a_freeze_refuses(repo):
    root, _ = repo
    assert FZ.check(root, image=IMG)


def test_clean_freeze_passes(repo):
    root, g = repo
    commit_freeze(root, g)
    assert FZ.check(root, image=IMG) == []


def test_changed_config_refused(repo):
    root, g = repo
    commit_freeze(root, g)
    (root / "config/safety.yaml").write_text("loosened\n")
    g("-c", "user.email=t@t", "-c", "user.name=t", "commit", "-qam", "change")
    bad = FZ.check(root, image=IMG)
    assert any("config/safety.yaml" in b for b in bad) and any("not the frozen commit" in b for b in bad)


def test_ignored_weight_file_change_refused(repo):
    root, g = repo
    commit_freeze(root, g)
    (root / "models/detector/det_v32_s.onnx").write_text("other weights\n")       # git-ignored: only the hash sees it
    assert any("det_v32_s.onnx" in b for b in FZ.check(root, image=IMG))


def test_dirty_tree_and_other_image_refused(repo):
    root, g = repo
    commit_freeze(root, g)
    (root / "notes.txt").write_text("x")
    bad = FZ.check(root, image="sha256:other")
    assert any("dirty" in b for b in bad) and any("image id differs" in b for b in bad)


def test_model_tree_change_refused(repo):
    root, g = repo
    commit_freeze(root, g)
    shutil.copy(root / "sim/models/a/model.sdf", root / "sim/models/a/extra.sdf")
    assert any("sim/models/" in b for b in FZ.check(root, image=IMG))


def test_write_needs_a_clean_tree(repo):
    root, _ = repo
    (root / "x.txt").write_text("x")
    with pytest.raises(SystemExit):
        FZ.write(root, "d", image=IMG)


def test_write_requires_the_user_ok_argument():
    with pytest.raises(SystemExit):
        FZ.main(["write"])


def test_forced_flags_are_exactly_what_the_chain_forces():
    import yaml
    flags = yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))
    assert set(FZ.FORCED) <= set(flags)
