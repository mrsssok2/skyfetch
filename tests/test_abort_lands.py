"""INC-2026-12-23-03 (S7 m05 run 2): the node hit its wall time limit and ended with the drone armed in the air; PX4's
offboard-loss failsafe landed it. Flag abort_lands: on any time limit / abort while airborne the node itself lands
(landing spot keeps the person and hexapod distances) and ends only after landed + disarmed or a hard cap."""
import math

import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core.config import safety
from skyfetch_mock.sim import MockSim

S = safety()
FLAGS = yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))
NODE = (REPO_ROOT / "ros2_ws/src/skyfetch_uav/skyfetch_uav/mission_node.py").read_text()


def hover_at(x, y, z=1.0):
    sim = MockSim([], uav_xy=(x, y), known_map=True)
    m = sim.mission
    sim.step()
    m.takeoff(alt=z)
    sim.run_until(lambda: m.state == "HOLD", 60)
    return sim, m


def test_flag_default_off():
    assert FLAGS["abort_lands"] is False


def test_abort_lands_in_place_when_clear():
    sim, m = hover_at(3.0, 2.0)
    m.abort_land("wall timeout")
    sim.run_until(lambda: sim.flight.state().landed and not sim.flight.state().armed, sim.t + 60)
    st = sim.flight.state()
    assert st.landed and not st.armed and math.dist(st.xy, (3.0, 2.0)) < 0.2
    assert ("abort_land", "wall timeout") in [(e[1], e[2]) for e in m.events]
    assert m.result is not None


def test_abort_landing_spot_keeps_the_person_distance():
    sim, m = hover_at(3.0, 2.0)
    sim.people = [(3.0, 3.6)]                       # 1.6 m away (a legal hover): the landing must keep >= pad_clear
    sim.step()
    m.abort_land("wall timeout")
    sim.run_until(lambda: sim.flight.state().landed, sim.t + 90)
    st = sim.flight.state()
    assert st.landed and math.dist(st.xy, (3.0, 3.6)) >= S["people"]["pad_clear_m"] - 0.05
    assert not sim.never.events, sim.never.events


def test_abort_on_the_ground_is_a_no_op():
    sim = MockSim([], uav_xy=(3.0, 2.0), known_map=True)
    sim.step()
    sim.mission.abort_land("wall timeout")
    assert sim.flight.state().landed


def test_node_wall_timeout_goes_through_abort_land():
    i = NODE.index('if time.time() - self.wall0 > self.get_parameter("wall_timeout_s").value:')
    block = NODE[i:i + 1500]
    assert "abort_lands" in block and "abort_land(" in block and "abort_max_s" in block
