from skyfetch_core.px4_mock import (ACCEPTED, CMD_ARM_DISARM, CMD_DO_SET_MODE, CMD_NAV_LAND, DENIED, NAV_AUTO_LAND,
                                    NAV_OFFBOARD, Px4Mock)

DT = 0.05


def stream(px, t, pos=(0, 0, -1.0)):
    px.offboard_control_mode(t)
    px.trajectory_setpoint(t, position=pos)


def test_offboard_needs_stream_and_arming_rules():
    px = Px4Mock()
    assert px.vehicle_command(0.0, CMD_DO_SET_MODE, 1, 6) == DENIED          # no setpoints yet
    stream(px, 0.0)
    assert px.vehicle_command(0.0, CMD_DO_SET_MODE, 1, 6) == ACCEPTED
    assert px.vehicle_command(0.0, CMD_ARM_DISARM, 1) == ACCEPTED


def _fly(px, until=8.0):
    t = 0.0
    stream(px, t)
    px.vehicle_command(t, CMD_DO_SET_MODE, 1, 6)
    px.vehicle_command(t, CMD_ARM_DISARM, 1)
    while t < until:
        stream(px, t)
        px.step(t, DT)
        t += DT
    return t


def test_climbs_with_speed_limit_and_refuses_disarm_in_air():
    px = Px4Mock()
    t = _fly(px)
    assert abs(px.pos[2] + 1.0) < 0.05 and not px.landed
    assert max(abs(v) for v in px.vel) <= 0.4 + 1e-9
    assert px.vehicle_command(t, CMD_ARM_DISARM, 0) == DENIED and px.armed


def test_offboard_loss_lands_and_auto_disarms():
    px = Px4Mock()
    t = _fly(px)
    while t < 20:                                   # stream stopped
        px.step(t, DT)
        t += DT
    assert px.failsafe and px.landed and not px.armed
    assert all(abs(v) <= 0.3 for v in px.touchdown_speeds)


def test_nav_land():
    px = Px4Mock()
    t = _fly(px)
    assert px.vehicle_command(t, CMD_NAV_LAND) == ACCEPTED and px.nav_state == NAV_AUTO_LAND
    while t < 20:
        px.offboard_control_mode(t)                 # heartbeat only: hover setpoints would block the land
                                                    # detection (INC-2026-12-20-09, tests/test_land_stream.py)
        px.step(t, DT)
        t += DT
    assert px.landed and not px.armed and not px.failsafe
