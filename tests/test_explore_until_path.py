"""Option (b) (user 2026-12-22, after d5): flag explore_until_hexapod_path. After the target is confirmed, the drone
returns only once its OWN map has a known-free hexapod route home -> target (unknown cells blocked, the hexapod's
clearance, door routes as the chain plans them); otherwise it keeps exploring. If the explore budget ends or there is no
goal left, it returns anyway with the target (FOUND, never NOT_FOUND) and records that the path is still unknown."""
import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core import mission as MI
from skyfetch_mock.chain import drone_phase

DEV2 = {s["id"]: s for s in yaml.safe_load(open(REPO_ROOT / "tests" / "dev" / "s5c_dev_v2.yaml"))["scenarios"]}
ON = {"explore_until_hexapod_path": True, "ugv_door_crossing": True}


def kinds(m):
    return [e[1] for e in m.events]


def test_off_returns_at_once():
    sim, drone = drone_phase(DEV2["d5_mini_cone"], overrides={})
    assert drone["result"] == "FOUND"
    assert "hexapod_path_unknown" not in kinds(sim.mission)


def test_known_path_at_confirm_returns_at_once():
    sim, drone = drone_phase(DEV2["d6_mini_toolbox"], overrides=ON)
    m = sim.mission
    assert drone["result"] == "FOUND" and "hexapod_path_known" in kinds(m)
    assert "hexapod_path_unknown" not in kinds(m)


def test_unknown_path_keeps_exploring_until_known(monkeypatch):
    calls = {"n": 0}
    real = MI.Mission._hex_path_ok

    def fake(self):
        calls["n"] += 1
        return False if calls["n"] <= 3 else real(self)
    monkeypatch.setattr(MI.Mission, "_hex_path_ok", fake)
    sim, drone = drone_phase(DEV2["d5_mini_cone"], overrides=ON)
    k = kinds(sim.mission)
    assert drone["result"] == "FOUND"
    assert k.index("hexapod_path_unknown") < k.index("hexapod_path_known")
    i, j = k.index("hexapod_path_unknown"), k.index("hexapod_path_known")
    assert any(x.startswith("explore") or x in ("goal", "frontier") for x in k[i:j]) or calls["n"] >= 4
    assert drone["landed"] and not drone["armed"]


def test_never_known_returns_with_the_target_not_not_found(monkeypatch):
    monkeypatch.setattr(MI.Mission, "_hex_path_ok", lambda self: False)
    sim, drone = drone_phase(DEV2["d5_mini_cone"], overrides=ON)
    k = kinds(sim.mission)
    assert drone["result"] == "FOUND"                         # the target was found: never NOT_FOUND / SEARCH_INCOMPLETE
    assert "hexapod_path_still_unknown" in k
    assert drone["landed"] and not drone["armed"]


def test_no_reconfirm_while_exploring_on(monkeypatch):
    monkeypatch.setattr(MI.Mission, "_hex_path_ok", lambda self: False)
    sim, _ = drone_phase(DEV2["d5_mini_cone"], overrides=ON)
    assert kinds(sim.mission).count("target_confirmed") == 1


def test_fast_check_agrees_with_the_chain_planner():
    """standoff_exists == (standoff is not None) on the mock maps of every dev scenario, unknown blocked."""
    from skyfetch_core import fetch_chain as FC
    from skyfetch_core import world_spec as W
    from skyfetch_core.config import load_yaml
    cfg = load_yaml("mission.yaml")
    dev1 = yaml.safe_load(open(REPO_ROOT / "tests" / "dev" / "s5c_dev_v1.yaml"))["scenarios"]
    n = 0
    for sc in list(DEV2.values()) + [s for s in dev1 if s["expect"] == "FETCHED"]:
        sim, drone = drone_phase(sc, overrides={})
        m = sim.mission
        est = tuple(drone["target"]["estimate_xy"])
        h = {"drone": {"xy": list(W.PAD)}, "low_cells": []}
        b = FC.blocked_for_hexapod(m.map, h, cfg, exclude_xy=est, unknown_blocked=True)
        slow = FC.standoff(m.map, b, W.HOME, est, sc["ask"]["class"], doors_u=cfg["ugv"]) is not None
        assert FC.standoff_exists(m.map, b, W.HOME, est, sc["ask"]["class"], doors_u=cfg["ugv"]) == slow
        n += 1
    assert n == 5


def test_background_runner_gives_the_same_outcome():
    from concurrent.futures import ThreadPoolExecutor

    import skyfetch_mock.sim as S
    ex = ThreadPoolExecutor(max_workers=1)
    real_init = S.MockSim.__init__

    def init(self, *a, **k):
        real_init(self, *a, **k)
        self.mission.path_runner = ex
    S.MockSim.__init__ = init
    try:
        sim, drone = drone_phase(DEV2["d6_mini_toolbox"], overrides=ON)
    finally:
        S.MockSim.__init__ = real_init
        ex.shutdown()
    assert drone["result"] == "FOUND" and "hexapod_path_known" in kinds(sim.mission)


def test_no_goal_snapshot_has_the_explorer_state(monkeypatch):
    """d2 2026-12-22: when the explorer gives up, the snapshot holds map, frontiers, blacklist, escape start, portals."""
    from skyfetch_core import mission as MI
    monkeypatch.setattr(MI.Mission, "_explore_goal", lambda self, xy: None)
    sim, drone = drone_phase(DEV2["d5_mini_cone"], overrides={"door_passage_edges": True, "door_align_crossing": True})
    snaps = [s for s in sim.mission.snapshots if s["why"] == "no reachable goal"]
    assert snaps and {"frontiers", "explorer_blacklist", "maps"} <= set(snaps[0])
    assert "escape_start" in snaps[0] or "door_graph_error" in snaps[0]
