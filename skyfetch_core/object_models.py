"""Object class + colour -> Gazebo model directory under sim/models/objects (one mapping for every spawner).
Covers EVERY class and colour of docs/heldout_mission_format.md §3 (user 2026-12-22: build all of them, so nothing
depends on knowing what a held-out suite uses), the large objects and the mannequin."""
from __future__ import annotations

from skyfetch_core import REPO_ROOT

SMALL = {"can": ("blue", "green", "red", "silver", "yellow"),
         "small_box": ("blue", "green", "purple", "red", "yellow"),
         "mini_cone": ("blue", "lime", "orange", "pink"),
         "mini_extinguisher": ("blue", "dark_green", "red"),
         "mini_toolbox": ("blue", "orange", "red", "yellow")}
LARGE = ("box", "toolbox", "fire_extinguisher", "traffic_cone", "barrel", "chair")
PERSON = "mannequin"
_LARGE_DIR = {"chair": "chair_brown"}                      # existing S4 model name
MODELS = REPO_ROOT / "sim" / "models" / "objects"


def model_name(cls: str, color=None) -> str:
    if cls in SMALL:
        if color not in SMALL[cls]:
            raise KeyError(f"{cls} has no colour {color!r} (brief §3: {SMALL[cls]})")
        return f"small_{cls}_{color}"
    if cls in LARGE:
        return _LARGE_DIR.get(cls, f"large_{cls}")
    if cls == PERSON:
        return "mannequin"
    raise KeyError(f"unknown class {cls!r}")


def all_models() -> list[tuple[str, str | None, str]]:
    out = [(c, k, model_name(c, k)) for c, cols in SMALL.items() for k in cols]
    out += [(c, None, model_name(c)) for c in LARGE]
    out.append((PERSON, None, model_name(PERSON)))
    return out
