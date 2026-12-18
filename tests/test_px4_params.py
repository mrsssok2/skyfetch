"""config/px4_params.yaml: pinned PX4 version, and failsafes that LAND, never terminate (CLAUDE.md rule 5)."""
from skyfetch_core.config import load_yaml


def test_version_pinned():
    d = load_yaml("px4_params.yaml")
    assert d["px4_version"] == "v1.17.0"          # user decision 2026-12-18
    assert d["px4_msgs_branch"] == "release/1.17"


def test_failsafes_land_never_terminate():
    p = load_yaml("px4_params.yaml")["params"]
    assert p["COM_OBL_RC_ACT"] == 4                # offboard loss -> Land (6 = Terminate forbidden)
    assert 0 < p["COM_OF_LOSS_T"] <= 1.0
    assert p["COM_RCL_EXCEPT"] & 4                 # bit 2: offboard not ended by missing RC (no RC in SITL)


def test_indoor_estimation():
    p = load_yaml("px4_params.yaml")["params"]
    assert p["EKF2_GPS_CTRL"] == 0 and p["EKF2_EV_CTRL"] == 15 and p["EKF2_HGT_REF"] == 3


def test_param_names_look_like_px4():
    for k, v in load_yaml("px4_params.yaml")["params"].items():
        assert k.isupper() and len(k) <= 16, k     # PX4 param names: upper case, max 16 chars
        assert isinstance(v, (int, float)) and not isinstance(v, bool), k


def test_px4_limits_match_safety_yaml():
    from skyfetch_core.config import safety
    p, s = load_yaml("px4_params.yaml")["params"], safety()
    assert p["MPC_XY_VEL_MAX"] <= s["speed"]["max_xy_mps"]
    assert p["MPC_Z_VEL_MAX_UP"] <= s["speed"]["max_up_mps"]
    assert p["MPC_Z_VEL_MAX_DN"] <= s["speed"]["max_down_mps"]
    assert p["MPC_LAND_SPEED"] < s["landing"]["touchdown_max_mps"]
    assert p["MPC_LAND_SPEED"] <= p["MPC_Z_VEL_MAX_DN"]
