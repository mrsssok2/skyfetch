"""CLAUDE.md rule 2: every feature flag defaults OFF unless the user decided otherwise (listed here + in the file)."""
import re
from pathlib import Path

import pytest
import yaml

from skyfetch_core import flags as F

# flag -> evidence + user decision. Empty until a flag passes its held-out test AND the user agrees.
DEFAULT_ON: dict[str, str] = {}


def _flags():
    return yaml.safe_load(F.FLAGS_PATH.read_text()) or {}


def test_every_flag_defaults_off():
    flags = _flags()
    assert isinstance(flags, dict)
    on = {k for k, v in flags.items() if v}
    assert on == set(DEFAULT_ON), f"default-on flags without a user decision: {on ^ set(DEFAULT_ON)}"


def test_flags_are_bool_and_named():
    for k, v in _flags().items():
        assert isinstance(v, bool), k
        assert re.fullmatch(r"[a-z][a-z0-9_]*", k), k


def test_default_on_documented_in_file():
    text = F.FLAGS_PATH.read_text()
    for k in DEFAULT_ON:
        line = next(l for l in text.splitlines() if l.startswith(f"{k}:"))
        assert "ON BY DEFAULT" in line, k


def test_every_flag_has_a_comment():
    for line in F.FLAGS_PATH.read_text().splitlines():
        if re.match(r"^[a-z][a-z0-9_]*:", line):
            assert "#" in line and len(line.split("#", 1)[1].strip()) > 5, f"flag without a description: {line}"


def test_unknown_flag_raises(tmp_path):
    p = tmp_path / "flags.yaml"
    p.write_text("demo_feature: false  # demo\n")
    F.load_flags.cache_clear()
    assert F.flag("demo_feature", path=p) is False
    assert F.flag("demo_feature", overrides={"demo_feature": True}, path=p) is True
    with pytest.raises(KeyError):
        F.flag("not_declared", path=p)
    F.load_flags.cache_clear()


def test_non_bool_flag_rejected(tmp_path):
    p = tmp_path / "flags.yaml"
    p.write_text("x: 1\n")
    F.load_flags.cache_clear()
    with pytest.raises(ValueError):
        F.load_flags(p)
    F.load_flags.cache_clear()


def test_code_uses_only_declared_flags():
    """Every flag("name") call in our code names a flag that exists in config/flags.yaml."""
    declared = set(_flags())
    pat = re.compile(r"""\bflag\(\s*["']([a-z0-9_]+)["']""")
    used = set()
    for path in F.REPO_ROOT.rglob("*.py"):
        rel = path.relative_to(F.REPO_ROOT)
        if rel.parts[0] in {".venv", "tests", "build", "install"} or rel == Path("skyfetch_core/flags.py"):
            continue
        used |= set(pat.findall(path.read_text(errors="ignore")))
    assert used <= declared, f"flags used but not declared: {used - declared}"
