"""INC-2026-12-20-09: PX4 never detected a floor landing because our node kept streaming offboard trajectory
setpoints (hover, vz NaN) during AUTO_LAND. They share uORB trajectory_setpoint with PX4's land task, so the land
detector's in_descend dropped at each of ours and ground contact never held (ulog of S3 explore run 2: ground_contact
0.5 s after our last setpoint at 144.404 s, landed 145.58 s, disarm). In landing mode Flight sends only the
offboard_control_mode heartbeat (so a person-under-the-drone abort can resume offboard at once)."""
from skyfetch_core import frames
from skyfetch_core.config import load_yaml
from skyfetch_core.flight import Flight
from skyfetch_core.px4_mock import NAV_AUTO_LAND, NAV_OFFBOARD, Px4Mock
from skyfetch_core.safety import SafetyFilter

CFG = load_yaml("mission.yaml")
DT = 0.05


class _Count(Px4Mock):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.tsp, self.ocm = [], []

    def trajectory_setpoint(self, t, position=None, velocity=None, heading=None):
        self.tsp.append((t, self.nav_state))
        super().trajectory_setpoint(t, position, velocity, heading)

    def offboard_control_mode(self, t):
        self.ocm.append((t, self.nav_state))
        super().offboard_control_mode(t)


def _hover():
    px = _Count(frames.enu_to_ned((2.0, 2.0, 0.0)))
    f = Flight(px, SafetyFilter(), CFG)
    t = 0.0
    f.takeoff(t, 1.0)
    while not (f.mode == "takeoff" and f.done()):
        f.tick(t, DT); px.step(t, DT); t += DT
    return px, f, t


def test_no_trajectory_setpoints_during_px4_land_and_it_disarms():
    px, f, t = _hover()
    f.land(t)
    t_land = t
    while px.status()["armed"]:
        f.tick(t, DT); px.step(t, DT); t += DT
        assert t - t_land < 30, "never disarmed: land detection blocked"
    assert not any(ns == NAV_AUTO_LAND for _, ns in px.tsp)
    assert any(ns == NAV_AUTO_LAND for _, ns in px.ocm)          # heartbeat kept


def test_mock_px4_blocks_land_detection_while_hover_setpoints_stream():
    """The mock reproduces the PX4 behaviour (so mission mocks catch a regression)."""
    px, f, t = _hover()
    f.land(t)
    t_land = t
    while t - t_land < 20:
        px.trajectory_setpoint(t, position=frames.enu_to_ned((2.0, 2.0, 1.0)))   # the old stream
        f.tick(t, DT); px.step(t, DT); t += DT
    assert px.status()["armed"] and px.status()["landed"]


def test_abort_landing_still_resumes_offboard():
    px, f, t = _hover()
    f.land(t)
    for _ in range(20):
        f.tick(t, DT); px.step(t, DT); t += DT
    assert f.resume_offboard(t, 0.8) == "ACCEPTED"
    px.step(t, DT)
    assert px.status()["nav_state"] == NAV_OFFBOARD
