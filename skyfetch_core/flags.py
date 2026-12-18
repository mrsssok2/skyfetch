"""Feature flags from config/flags.yaml (CLAUDE.md rule 2: every new feature default OFF).

Use `flag("name")` everywhere: an undeclared name raises, so a feature cannot exist without its flags.yaml entry.
Overrides (tests, launch args) go through `flag("name", overrides={...})`, never by editing the file.
"""
from __future__ import annotations

from functools import lru_cache
from pathlib import Path

import yaml

from skyfetch_core import REPO_ROOT

FLAGS_PATH = REPO_ROOT / "config" / "flags.yaml"


@lru_cache(maxsize=None)
def load_flags(path: Path = FLAGS_PATH) -> dict[str, bool]:
    data = yaml.safe_load(Path(path).read_text()) or {}
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a mapping of flag -> bool")
    for k, v in data.items():
        if not isinstance(v, bool):
            raise ValueError(f"{path}: flag {k!r} must be true/false, got {v!r}")
    return dict(data)


def flag(name: str, overrides: dict[str, bool] | None = None, path: Path = FLAGS_PATH) -> bool:
    flags = load_flags(path)
    if name not in flags:
        raise KeyError(f"unknown flag {name!r}: declare it in config/flags.yaml (default false)")
    if overrides and name in overrides:
        return bool(overrides[name])
    return flags[name]
