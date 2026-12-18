from skyfetch_core.config import load_yaml, safety
from skyfetch_core.ugv_fetch import (DELIVERED, GRASP_FAILED, NOT_FOUND, REFUSED_PAYLOAD, STOPPED, FetchGoal,
                                     FetchMachine)


class ScriptPort:
    """Port whose actions finish immediately with scripted results (default ok)."""

    def __init__(self, fails=None):
        self.fails = dict(fails or {})
        self.calls, self.cur = [], None

    def start(self, action, **kw):
        self.calls.append(action)
        self.cur = action

    def poll(self):
        n = self.fails.get(self.cur, 0)
        if n:
            self.fails[self.cur] = n - 1
            return ("fail", {})
        return ("ok", {"xy": (5.0, 5.0)} if self.cur == "search" else {})


def run(port, overrides=None, cls="can"):
    m = FetchMachine(port, safety(), load_yaml("mission.yaml"), overrides)
    m.start(FetchGoal(cls, "red", (6.0, 6.0), (1.0, 3.0)))
    for _ in range(100):
        if m.tick() is not None:
            break
    return m


def test_happy_path_order():
    m = run(ScriptPort())
    assert m.result == DELIVERED
    assert m.port.calls == ["navigate", "approach", "align", "grasp", "verify", "fold", "navigate", "place"]


def test_grasp_retries_then_gives_up():
    assert run(ScriptPort({"grasp": 2})).result == DELIVERED
    assert run(ScriptPort({"grasp": 9})).result == GRASP_FAILED


def test_payload_refused_before_moving():
    m = run(ScriptPort(), cls="box")
    assert m.result == REFUSED_PAYLOAD and m.port.calls == []


def test_local_search_flag_default_off():
    assert run(ScriptPort({"align": 9})).result == NOT_FOUND
    m = run(ScriptPort({"align": 3}), overrides={"ugv_local_search": True})
    assert "search" in m.port.calls and m.result == DELIVERED


def test_stop_is_final():
    m = FetchMachine(ScriptPort(), safety(), load_yaml("mission.yaml"))
    m.start(FetchGoal("can", "red", (6.0, 6.0), (1.0, 3.0)))
    m.stop()
    assert m.result == STOPPED and m.port.calls[-1] == "stand"
