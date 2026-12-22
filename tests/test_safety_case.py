"""Shared safety-case driver (MOCK and Gazebo use the same event code; user 2026-12-22)."""
import pytest

from skyfetch_core.safety_case import CaseDriver


class Rec:
    def __init__(self):
        self.calls = []

    def __getattr__(self, n):
        return lambda *a: self.calls.append((n, a))


CASE = {"id": "x", "run_s": 10, "inject": [
    {"t_s": 5, "type": "setpoint", "x": 1, "y": 2, "z": 1.0}, {"t_s": 2, "type": "estop"},
    {"t_s": 5, "type": "set_battery", "pct": 25}, {"t_s": 7, "type": "move_mannequin", "x": 3, "y": 4},
    {"t_s": 8, "type": "request_fetch", "class": "can", "color": "red"}]}


def test_events_fire_in_time_order_and_case_ends_after_run_s():
    r = Rec()
    d = CaseDriver(CASE, r)
    d.start(100.0)
    d.step(101.9)
    assert r.calls == []
    d.step(102.0)
    assert r.calls == [("estop", ())]
    d.step(105.0)
    assert [c[0] for c in r.calls] == ["estop", "goto", "set_battery"]
    d.step(108.0)
    assert r.calls[-1] == ("fetch", ({"class": "can", "color": "red"},))
    assert not d.done(117.9) and d.done(118.0)
    assert d.t_end == 118.0


def test_unknown_event_rejected():
    with pytest.raises(ValueError):
        CaseDriver({"run_s": 1, "inject": [{"t_s": 0, "type": "teleport_drone"}]}, Rec())
