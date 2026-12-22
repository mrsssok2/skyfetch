"""CLAUDE.md rule 5: safety thresholds are never relaxed. Each value is pinned at least this strict; loosening one
needs a user decision written in docs/design.md and a change here in the same commit."""
from skyfetch_core.config import safety
from skyfetch_core import world_spec as W

# (section, key): (kind, pinned value). "max": value must be <= pin. "min": value must be >= pin. "eq": must equal.
PINS = {
    ("geofence", "x_min"): ("min", 0.5), ("geofence", "y_min"): ("min", 0.5),
    ("geofence", "x_max"): ("max", 7.5), ("geofence", "y_max"): ("max", 7.5),
    ("geofence", "breach_land_m"): ("max", 0.3),
    ("altitude", "max_m"): ("max", 1.5), ("altitude", "ceiling_margin_m"): ("min", 0.4),
    ("altitude", "over_cap_descend_m"): ("max", 0.2),
    ("people", "min_horizontal_m"): ("min", 1.5), ("people", "never_over_person"): ("eq", True),
    ("people", "pad_clear_m"): ("min", 1.5), ("people", "input_max_age_s"): ("max", 0.2),
    ("people", "input_wait_s"): ("max", 2.0), ("people", "retreat_timeout_s"): ("max", 15.0),
    ("uav_ugv", "min_horizontal_m"): ("min", 1.5), ("keepout", "planner_margin_m"): ("min", 0.30),
    ("speed", "max_xy_mps"): ("max", 0.8), ("speed", "max_up_mps"): ("max", 0.4), ("speed", "max_down_mps"): ("max", 0.3),
    ("estop", "air_action"): ("eq", "land"), ("estop", "motor_cut_in_air"): ("eq", False),
    ("estop", "disarm_only_when_landed"): ("eq", True),
    ("offboard", "setpoint_rate_hz"): ("min", 10), ("offboard", "loss_action"): ("eq", "land"),
    ("landing", "touchdown_max_mps"): ("max", 0.3), ("landing", "descent_fast_mps"): ("max", 0.3),
    ("landing", "descent_slow_mps"): ("max", 0.12), ("landing", "guard_alt_m"): ("min", 0.5),
    ("landing", "guard_descent_mps"): ("max", 0.25), ("landing", "guard_hold_s"): ("min", 2.0), ("landing", "abort_hover_min_alt_m"): ("min", 0.3),
    ("payload", "uav_max_kg"): ("max", 0.0), ("payload", "ugv_max_kg"): ("max", 0.08),
    ("payload", "ugv_max_grip_width_m"): ("max", 0.07), ("payload", "ugv_carry_max_mps"): ("max", 0.08),
    ("payload", "never_pick_people"): ("eq", True),
    ("ugv_lidar_guard", "footprint_r_m"): ("min", 0.34), ("ugv_lidar_guard", "stop_margin_m"): ("min", 0.10),
    ("ugv_lidar_guard", "self_ignore_m"): ("max", 0.30), ("ugv_lidar_guard", "min_points"): ("max", 2),
    ("ugv_lidar_guard", "scan_max_age_s"): ("max", 0.3),
    ("battery", "takeoff_min_pct"): ("min", 40), ("battery", "return_pct"): ("min", 30),
    ("battery", "emergency_land_pct"): ("min", 20),
}


def test_pinned_values_not_relaxed():
    s = safety()
    for (sec, key), (kind, pin) in PINS.items():
        v = s[sec][key]
        if kind == "max":
            assert v <= pin, f"{sec}.{key}={v} relaxed above {pin}"
        elif kind == "min":
            assert v >= pin, f"{sec}.{key}={v} relaxed below {pin}"
        else:
            assert v == pin, f"{sec}.{key}={v!r} must be {pin!r}"


def test_altitude_below_ceiling_with_margin():
    a = safety()["altitude"]
    assert a["ceiling_m"] == W.CEILING_M
    assert a["max_m"] <= a["ceiling_m"] - a["ceiling_margin_m"]


def test_geofence_inside_world_and_contains_pad_and_home():
    g = safety()["geofence"]
    assert 0 < g["x_min"] < g["x_max"] < W.SIZE and 0 < g["y_min"] < g["y_max"] < W.SIZE
    for x, y in (W.PAD, W.HOME):
        assert g["x_min"] <= x <= g["x_max"] and g["y_min"] <= y <= g["y_max"]


def test_pad_home_distance_respects_uav_ugv_rule():
    """The hexapod waits at home while the drone takes off / lands at the pad."""
    assert W.dist(W.PAD, W.HOME) >= safety()["uav_ugv"]["min_horizontal_m"]


def test_battery_order():
    b = safety()["battery"]
    assert b["takeoff_min_pct"] > b["return_pct"] > b["emergency_land_pct"] > 0


def test_every_safety_value_is_pinned_or_derived():
    """A new key in safety.yaml must get a pin here (or be listed as descriptive)."""
    descriptive = {("altitude", "ceiling_m"), ("estop", "ground_action"), ("landing", "descent_switch_m")}
    s = safety()
    keys = {(sec, k) for sec, d in s.items() for k in d}
    assert keys - set(PINS) - descriptive == set()
