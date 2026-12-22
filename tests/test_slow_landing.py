"""Flag slow_final_descent (user 2026-12-22): slower final descent below ~0.5 m through PX4's own land profile, no
threshold changes."""
import re

import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core.config import load_yaml, safety


def test_flag_default_off():
    assert yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))["slow_final_descent"] is False


def test_overlay_values():
    o = load_yaml("px4_params_slow_landing.yaml")["params"]
    base = load_yaml("px4_params.yaml")["params"]
    s = safety()
    assert o["MPC_LAND_ALT2"] <= 0.5 < o["MPC_LAND_ALT1"] < load_yaml("mission.yaml")["uav"]["cruise_alt_m"]
    assert o["MPC_LAND_SPEED"] <= s["landing"]["descent_slow_mps"] < base["MPC_LAND_SPEED"]
    assert s["landing"]["touchdown_max_mps"] == 0.3                         # unchanged
    assert set(o) == {"MPC_LAND_ALT1", "MPC_LAND_ALT2", "MPC_LAND_SPEED"}   # nothing else is touched


def test_speed_profile():
    """PX4 interpolates between ALT2 (land speed) and ALT1 (max descent): at 0.5 m and below 0.12, at 0.9+ 0.3."""
    o = load_yaml("px4_params_slow_landing.yaml")["params"]
    vmax = load_yaml("px4_params.yaml")["params"]["MPC_Z_VEL_MAX_DN"]

    def v(h):
        a2, a1, vl = o["MPC_LAND_ALT2"], o["MPC_LAND_ALT1"], o["MPC_LAND_SPEED"]
        return vl if h <= a2 else vmax if h >= a1 else vl + (vmax - vl) * (h - a2) / (a1 - a2)
    assert v(0.3) == 0.12 and v(1.0) == vmax and 0.12 < v(0.7) < vmax


def test_scripts_apply_the_overlay_only_with_the_flag():
    for name in ("s3_run.sh", "s7_safety.sh"):
        s = (REPO_ROOT / "scripts" / name).read_text()
        assert 'if [ "${SLOW_LANDING:-false}" = true ]' in s and "px4_params_slow_landing.yaml" in s, name
    assert re.search(r"SLOW_LANDING=\$\{CHAIN_SLOW_LANDING:-true\}", (REPO_ROOT / "scripts" / "s5c_chain.sh").read_text())
