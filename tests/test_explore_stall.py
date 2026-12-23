"""INC-2026-12-23-06 (S7 m05 run 2): 2446 PLAN-GO-LOOK cycles at one spot in room B for 48 min. Causes: (1) the explore
time limit never fired - explore_t0 = 0.0 at fetch() and `explore_t0 or t` treats 0.0 as unset; (2) the explorer
re-picked a view goal whose gain never appeared. Fix: (1) `is None` check (bug); (2) flag explore_stall_blacklist:
a goal picked again within stall_goal_m with < stall_min_new_cells new known cells is blacklisted."""
import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_mock.sim import MockSim

FLAGS = yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))
SRC = (REPO_ROOT / "skyfetch_core" / "mission.py").read_text()


def test_flag_default_off():
    assert FLAGS["explore_stall_blacklist"] is False


def test_explore_time_limit_counts_from_t0_zero():
    assert "(self.explore_t0 or self.t)" not in SRC
    sim = MockSim([], known_map=False)
    m = sim.mission
    m.cfg = dict(m.cfg, uav=dict(m.cfg["uav"], explore_max_s=20.0))
    assert m.t == 0.0
    m.fetch({"class": "can", "color": "red"})
    assert m.explore_t0 == 0.0
    sim.run_until(lambda: m.state not in ("TAKEOFF", "EXPLORE_PLAN", "EXPLORE_GO", "EXPLORE_LOOK", "IDLE"), 200)
    assert "explore_timeout" in [e[1] for e in m.events], [e[1] for e in m.events][-5:]


def test_stalled_goal_is_blacklisted():
    sim = MockSim([], known_map=False, overrides={"explore_stall_blacklist": True})
    m = sim.mission
    m._stall_note(("view", 2.0, 2.0, 0.0), known=100)
    assert not m.explorer.blacklist
    m._stall_note(("view", 2.05, 2.0, 0.0), known=101)          # same spot, ~no new cells
    assert (2.05, 2.0) in [tuple(b) for b in m.explorer.blacklist]
    m._stall_note(("view", 5.0, 2.0, 0.0), known=200)
    assert len(m.explorer.blacklist) == 1
