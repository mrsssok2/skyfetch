from skyfetch_core.safety import (CLAMP, LAND, MOVE_AWAY, PASS, REFUSE, REJECT, RETURN, DESCEND, SafetyFilter,
                                  UavState)

S = SafetyFilter()


def air(x, y, z=1.0, **kw):
    return UavState(x, y, z, armed=True, landed=False, **kw)


def test_clamps_fence_and_altitude():
    d = S.filter_setpoint(air(2, 1), (9.0, 1.0, 1.0))
    assert d.action == CLAMP and d.rule == "geofence" and d.setpoint == (7.5, 1.0, 1.0)
    d = S.filter_setpoint(air(2, 1), (2.0, 1.0, 2.4))
    assert d.action == CLAMP and d.rule == "altitude" and d.setpoint[2] == 1.5
    assert S.filter_setpoint(air(2, 1), (3.0, 1.0, 1.0)).action == PASS


def test_rejects_person_and_hexapod_and_path_over_person():
    assert S.filter_setpoint(air(2, 1), (3.0, 2.0, 1.0), people=[(3.0, 2.8)]).rule == "people"
    # goal far from the person, but the straight path passes over them
    assert S.filter_setpoint(air(1, 2), (6.0, 2.0, 1.0), people=[(3.5, 2.0)]).action == REJECT
    assert S.filter_setpoint(air(2, 1), (1.5, 2.8, 1.0), ugv=(1.0, 3.0)).rule == "uav_ugv"


def test_speed_limits():
    v, c = S.limit_velocity((2.0, 0.0, -1.0))
    assert c and abs(v[0] - 0.8) < 1e-9 and v[2] == -0.3


def test_monitor_priorities():
    assert S.monitor(air(3, 1), estop=True).action == LAND
    assert S.monitor(air(3, 1, battery_pct=15)).action == LAND
    assert S.monitor(air(3, 1, battery_pct=25)).action == RETURN
    assert S.monitor(air(0.1, 1)).action == LAND                    # 0.4 m outside the fence
    assert S.monitor(air(3, 1, z=1.8)).action == DESCEND
    d = S.monitor(air(3, 3), people=[(3.0, 4.0)])
    assert d.action == MOVE_AWAY and d.rule == "people"
    assert abs(((d.setpoint[0] - 3) ** 2 + (d.setpoint[1] - 4) ** 2) ** 0.5 - 1.8) < 1e-6   # 1.5 m + 0.3 m
    d = S.monitor(air(3, 1), people=[(3.0, 2.0)])                       # away point clamped into the fence
    assert d.action == MOVE_AWAY and d.setpoint[1] == 0.5
    assert S.monitor(UavState(3, 1, 0.0, landed=True), estop=True) is None   # on the ground nothing to do


def test_estop_never_motor_cut():
    assert S.c["estop"]["air_action"] == "land" and S.c["estop"]["motor_cut_in_air"] is False
    assert not S.check_disarm(air(3, 1))


def test_takeoff_and_fetch_checks():
    ground = UavState(1, 1, 0.0, battery_pct=80)
    assert S.check_takeoff(ground, people=[(2.0, 1.8)]).action == REFUSE
    assert S.check_takeoff(UavState(1, 1, 0.0, battery_pct=35)).rule == "battery"
    assert S.check_takeoff(ground, ugv=(1.0, 3.0)).action != REFUSE      # pad-home distance 2.0 m
    assert S.check_fetch("box").action == REFUSE and S.check_fetch("mannequin").action == REFUSE
    assert S.check_fetch("can").action != REFUSE
