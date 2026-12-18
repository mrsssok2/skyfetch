"""INC-2026-12-18-06: after takeoff, hold() must keep the COMMANDED altitude, not the measured one (takeoff counts as
done within 0.08 m, so freezing the measured z hovered ~0.08 m low in PX4 SITL)."""
from skyfetch_core import frames
from skyfetch_core.config import load_yaml
from skyfetch_core.flight import Flight
from skyfetch_core.px4_mock import Px4Mock
from skyfetch_core.safety import SafetyFilter

DT = 0.05


def _flight():
    px = Px4Mock(frames.enu_to_ned((1.0, 1.0, 0.0)))
    return px, Flight(px, SafetyFilter(), load_yaml("mission.yaml"))


def _run(px, f, t, secs):
    for _ in range(int(secs / DT)):
        f.tick(t, DT)
        px.step(t, DT)
        t += DT
    return t


def test_hold_after_takeoff_keeps_commanded_altitude():
    px, f = _flight()
    t = 0.0
    f.takeoff(t, 1.0)
    while not (f.mode == "takeoff" and f.done()):
        t = _run(px, f, t, DT)
        assert t < 60
    assert abs(f.state().z - 1.0) > 0.005            # takeoff is "done" before the exact altitude: the case that bit
    f.hold()
    assert f.carrot[2] == 1.0 and f.path_z == 1.0
    t = _run(px, f, t, 10.0)
    assert abs(f.state().z - 1.0) < 0.03


def test_hold_on_ground_keeps_ground():
    px, f = _flight()
    f.hold()
    assert f.carrot[2] == f.state().z
