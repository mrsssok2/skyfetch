"""INC-2026-12-21-04: the offboard setpoint stream must not stop while the control thread plans (S3 run 8: 12/12 gaps
> 0.3 s, max 0.608 s, at EXPLORE_PLAN ticks; COM_OF_LOSS_T 1.0 s). A real hang must still reach PX4's failsafe."""
import time

from skyfetch_core.stream_guard import StreamGuard


class FakePx4:
    def __init__(self):
        self.calls = []

    def offboard_control_mode(self, t):
        self.calls.append(("hb", time.monotonic(), t))

    def trajectory_setpoint(self, t, position=None, velocity=None, heading=None):
        self.calls.append(("sp", time.monotonic(), position))

    def status(self):
        return {"armed": True}


def _gaps(calls, kind):
    ts = [c[1] for c in calls if c[0] == kind]
    return max(b - a for a, b in zip(ts, ts[1:])) if len(ts) > 1 else 0.0


def test_a_blocked_control_loop_does_not_open_a_gap():
    px = FakePx4()
    g = StreamGuard(px, period=0.02, stale=0.06, max_hold=1.5)
    for k in range(10):                                         # normal 20 Hz loop
        g.offboard_control_mode(k * 0.05)
        g.trajectory_setpoint(k * 0.05, position=(1.0, 2.0, -1.0), heading=0.3)
        time.sleep(0.05)
    time.sleep(0.6)                                             # planning stall (run 8: up to 0.608 s)
    g.offboard_control_mode(1.0)
    g.trajectory_setpoint(1.0, position=(1.0, 2.0, -1.0), heading=0.3)
    g.stop()
    assert _gaps(px.calls, "hb") < 0.15 and _gaps(px.calls, "sp") < 0.15
    rep = [c for c in px.calls if c[0] == "sp" and c[2] == (1.0, 2.0, -1.0)]
    assert len(rep) > 12 and g.resends > 0 and g.max_main_gap >= 0.55


def test_landing_cycle_repeats_only_the_heartbeat():
    px = FakePx4()
    g = StreamGuard(px, period=0.02, stale=0.06, max_hold=1.5)
    g.offboard_control_mode(0.0)                                # AUTO_LAND: heartbeat only (INC-2026-12-20-09)
    time.sleep(0.4)
    g.stop()
    assert [c[0] for c in px.calls].count("sp") == 0 and [c[0] for c in px.calls].count("hb") > 3


def test_a_real_hang_still_reaches_px4s_failsafe():
    px = FakePx4()
    g = StreamGuard(px, period=0.02, stale=0.06, max_hold=0.3)
    g.offboard_control_mode(0.0)
    g.trajectory_setpoint(0.0, position=(0, 0, -1))
    time.sleep(0.8)                                             # the loop never comes back
    n = len(px.calls)
    time.sleep(0.3)
    g.stop()
    assert len(px.calls) == n                                   # stopped repeating after max_hold
    last = max(c[1] for c in px.calls)
    first = min(c[1] for c in px.calls)
    assert last - first <= 0.3 + 0.1


def test_other_calls_pass_through():
    px = FakePx4()
    g = StreamGuard(px, start=False)
    assert g.status() == {"armed": True}


def test_a_velocity_command_is_never_repeated_only_zero_velocity_hold():
    """User 2026-12-21: the guard may only re-send position setpoints; after a velocity command it sends zero velocity
    (hold), never the stale velocity."""
    px = FakePx4()
    sent = []
    px.trajectory_setpoint = lambda t, position=None, velocity=None, heading=None: sent.append((position, velocity, heading))
    g = StreamGuard(px, period=0.02, stale=0.06, max_hold=1.5)
    g.offboard_control_mode(0.0)
    g.trajectory_setpoint(0.0, velocity=(0.5, -0.2, 0.1), heading=0.4)          # moving
    time.sleep(0.3)                                                              # control thread busy
    g.offboard_control_mode(0.3)
    g.trajectory_setpoint(0.3, position=(1.0, 2.0, -1.0), velocity=(0.3, 0.0, 0.0), heading=0.4)   # pos + feed-forward
    time.sleep(0.3)
    g.stop()
    repeats = sent[1:]
    assert repeats and all(v is not None for _, v, _ in repeats)
    moving = [r for r in repeats if r[0] is None]
    assert moving and all(v == (0.0, 0.0, 0.0) and h == 0.4 for _, v, h in moving)          # zero velocity, heading kept
    reps_after_pos = [r for r in repeats if r[0] == (1.0, 2.0, -1.0)]
    assert len(reps_after_pos) >= 3
    # the one call made by the control thread itself carries its own velocity; every GUARD repeat is zero velocity
    assert sum(1 for r in reps_after_pos if r[1] == (0.3, 0.0, 0.0)) == 1
    assert all(r[1] == (0.0, 0.0, 0.0) for r in reps_after_pos if r[1] != (0.3, 0.0, 0.0))
    assert not any(r[1] == (0.5, -0.2, 0.1) for r in repeats)                     # the stale velocity: never repeated
