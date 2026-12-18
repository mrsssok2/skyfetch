"""Read-only access to config/*.yaml (safety thresholds live ONLY in config/safety.yaml)."""
from __future__ import annotations

from pathlib import Path

import yaml

from skyfetch_core import REPO_ROOT

CONFIG_DIR = REPO_ROOT / "config"


def load_yaml(name: str, config_dir: Path = CONFIG_DIR) -> dict:
    data = yaml.safe_load((Path(config_dir) / name).read_text())
    if not isinstance(data, dict):
        raise ValueError(f"{name}: expected a mapping")
    return data


def safety(config_dir: Path = CONFIG_DIR) -> dict:
    return load_yaml("safety.yaml", config_dir)
