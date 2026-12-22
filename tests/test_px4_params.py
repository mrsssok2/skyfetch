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
    assert p["EKF2_GPS_CTRL"] == 0 and p["EKF2_EV_CTRL"] == 11 and p["EKF2_HGT_REF"] == 3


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


def test_indoor_height_from_vision_only():
    """INC-2026-12-22-12 (d3 touchdown 0.364 m/s): EKF2's height lagged the truth by 0.18 m with IMU gaps; vision height
    was fused at sigma 0.1 m (EKF2_EVP_NOISE default floor) and baro height was fused too. User 2026-12-22: baro height
    OFF indoors, vision the primary height reference with a stronger weight."""
    p = load_yaml("px4_params.yaml")["params"]
    assert p["EKF2_BARO_CTRL"] == 0
    assert p["EKF2_HGT_REF"] == 3 and p["EKF2_EV_CTRL"] & 2          # vision height fused and the reference
    assert 0.01 <= p["EKF2_EVP_NOISE"] <= 0.03                       # PX4 min 0.01; was the default 0.1
