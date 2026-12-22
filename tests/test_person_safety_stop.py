"""INC-2026-12-22-10 design change (user 2026-12-22, after Gazebo dev s12): for a PERSON-proximity violation the
safety stop does NOT land in place. It (1) holds altitude (never descends or climbs over the person), (2) moves
horizontally directly away from the person to the nearest known-free spot >= person limit + margin, (3) lands there.
Land in place only as a last resort (no spot / move fails / timeout), with the reason recorded. Operator e-stop still
lands in place. Never-events stay never-events."""
import math

from skyfetch_core.config import safety
from skyfetch_core.scoring import NeverMonitor
from skyfetch_mock.sim import MockSim

S = safety()
LIMIT = S["people"]["min_horizontal_m"] + S["keepout"]["planner_margin_m"]


def hover_at(x, y, z=1.0):
    sim = MockSim([], uav_xy=(x, y), known_map=True)
    m = sim.mission
    sim.step()
    m.takeoff(alt=z)
    sim.run_until(lambda: m.state == "HOLD", 60)
    return sim, m


def run_retreat(sim, m, person):
    sim.people = [person]
    sim.step()
    z0 = sim.flight.state().z
    m.person_safety_stop()
    zs, track = [], []
    sim.run_until(lambda: (zs.append(sim.flight.state().z), track.append(sim.flight.state().xy),
                           sim.flight.state().landed and m.state in ("EMERGENCY_LAND", "DONE"))[-1], sim.t + 60)
    return z0, zs, track


def test_threshold_pinned():
    assert S["people"]["retreat_timeout_s"] <= 15.0


def test_retreats_directly_away_holding_altitude_then_lands_clear():
    sim, m = hover_at(3.0, 2.0)
    person = (3.0, 3.2)                                     # 1.2 m north of the drone (s12-like)
    z0, zs, track = run_retreat(sim, m, person)
    kinds = [(e[1], e[2]) for e in m.events]
    assert any(k == "safety_stop" and r.startswith("retreat") for k, r in kinds), kinds
    land_i = next(i for i, xy in enumerate(track) if math.dist(xy, track[-1]) < 0.02)
    assert max(zs[:land_i]) <= z0 + 0.05                    # never climbs
    assert min(zs[:max(1, land_i - 1)]) >= z0 - 0.15        # no descent before the retreat spot
    d = [math.dist(xy, person) for xy in track]
    assert all(b >= a - 0.02 for a, b in zip(d, d[1:]))     # never towards the person
    assert d[-1] >= LIMIT - 0.05                            # lands >= limit + margin from the person
    assert sim.flight.state().landed
    assert track[-1][1] < 2.0                               # moved away (south), not over the person


def test_operator_estop_still_lands_in_place():
    sim, m = hover_at(3.0, 2.0)
    xy0 = sim.flight.state().xy
    m.estop()
    sim.run_until(lambda: sim.flight.state().landed, sim.t + 30)
    assert math.dist(sim.flight.state().xy, xy0) < 0.1


def test_no_free_spot_lands_in_place_with_reason():
    sim, m = hover_at(0.7, 0.7)                             # corner of the fence (0.5, 0.5)
    sim.people = [(1.3, 1.3), (0.7, 1.9), (1.9, 0.7)]       # around: every way out is blocked by people or the fence
    sim.step()
    m.person_safety_stop()
    sim.run_until(lambda: sim.flight.state().landed, sim.t + 30)
    assert any(e[1] == "safety_stop" and "land_in_place" in e[2] for e in m.events)


def test_never_event_records_its_end_and_injection_window():
    n = NeverMonitor(S)
    n.injected_until = 12.0
    for t in (10.0, 10.5, 11.0):
        n.update(t, (3.0, 2.0, 1.0), 0.0, True, False, [(3.0, 3.2)], None, height=1.0)
    e = n.events["person_distance"]
    assert e["during_injection"] and e["last_t"] == 11.0 and e["injected_until"] == 12.0
