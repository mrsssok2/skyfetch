"""Door crossing (user 2026-12-20, option b): align with the door earlier and cross slowly; the world is unchanged.

The drone knows only its map, so a door is found as a narrow free gap along the planned path. The path is rebuilt as
  ... -> approach point (door_approach_m before the door, on its centreline; wait until aligned)
      -> door centre -> exit point (door_approach_m past it), both at door_cross_speed_mps -> ...
Behind the default-off flag door_align_crossing.
"""
import math

import pytest

from skyfetch_core import frames
from skyfetch_core import grid as G
from skyfetch_core import world_spec as W
from skyfetch_core.config import load_yaml
from skyfetch_core.doors import align_path, find_doorways
from skyfetch_core.doorway_route import ROUTE_ROOMS, doorway_route
from skyfetch_core.flight import Flight
from skyfetch_core.px4_mock import Px4Mock
from skyfetch_core.planner import plan
from skyfetch_core.safety import SafetyFilter

CFG = load_yaml("mission.yaml")
U = CFG["uav"]
RES = 0.05                                   # slam_toolbox resolution (uav_slam_toolbox.yaml)
ROOM_PT = {"A": (2.0, 2.0), "B": (6.0, 2.0), "C": (6.0, 6.0), "D": (2.0, 6.0)}
CROSSINGS = [("A-B", "A", "B"), ("B-C", "B", "C"), ("C-D", "C", "D"), ("D-A", "D", "A")]


@pytest.fixture(scope="module")
def truth():
    g = G.truth_grid(RES)
    return g, G.blocked_mask(g, U["wall_clearance_m"], True)


def _normal(name):
    axis = W.DOORS[name][0]
    return (1.0, 0.0) if axis == "x" else (0.0, 1.0)      # door in a wall at x = c -> crossing along x


def _lateral(name, p):
    axis, c, lo, hi = W.DOORS[name]
    m = (lo + hi) / 2
    return abs(p[1] - m) if axis == "x" else abs(p[0] - m)


def _crossings():
    for name, r1, r2 in CROSSINGS:
        yield name, ROOM_PT[r1], ROOM_PT[r2]
        yield name, ROOM_PT[r2], ROOM_PT[r1]


def test_finds_each_door_in_both_directions(truth):
    g, blocked = truth
    for name, a, b in _crossings():
        pts = plan(g, a, b, U["wall_clearance_m"], blocked=blocked)
        doors = find_doorways(g, pts, U["door_narrow_m"])
        assert len(doors) == 1, (name, a, b, doors)
        d = doors[0]
        assert math.dist(d.centre, W.door_centre(name)) < 0.03, (name, d)
        n = _normal(name)
        assert abs(abs(d.normal[0] * n[0] + d.normal[1] * n[1]) - 1.0) < 1e-3
        travel = (b[0] - a[0], b[1] - a[1])
        assert d.normal[0] * travel[0] + d.normal[1] * travel[1] > 0       # normal points along the travel
        assert 0.9 < d.width < 1.1


def test_no_doorway_inside_a_room(truth):
    g, blocked = truth
    for a, b in (((1.0, 1.0), (3.0, 3.0)), ((0.5, 0.6), (0.5, 3.4)), ((4.6, 0.6), (7.4, 3.4))):
        pts = plan(g, a, b, U["wall_clearance_m"], blocked=blocked)
        assert find_doorways(g, pts, U["door_narrow_m"]) == []
        out, doors = align_path(g, blocked, pts, U)
        assert doors == [] and [p[:2] for p in out] == [tuple(p) for p in pts]


def test_align_path_approaches_on_the_centreline_and_crosses_slowly(truth):
    g, blocked = truth
    for name, a, b in _crossings():
        pts = plan(g, a, b, U["wall_clearance_m"], blocked=blocked)
        out, doors = align_path(g, blocked, pts, U)
        assert len(doors) == 1
        i = doors[0]["index"]
        app, cen, ext = out[i - 1], out[i], out[i + 1]
        c = W.door_centre(name)
        assert math.dist(cen[:2], c) < 0.03
        for p in (app, ext):          # 1.2 m before / past the door, on its centreline
            assert abs(math.dist(p[:2], cen[:2]) - U["door_approach_m"]) < 1e-6
            assert _lateral(name, p) < 0.03
        assert app[3] == U["door_align_tol_m"]                 # wait at the approach point until aligned
        assert cen[2] == ext[2] == U["door_cross_speed_mps"]   # slow over approach -> centre -> exit
        assert out[0][:2] == tuple(pts[0]) and out[-1][:2] == tuple(pts[-1])
        for p, q in zip(out, out[1:]):                         # every segment stays clear of walls
            assert G.line_clear(g, blocked, p[:2], q[:2]), (name, p, q)


def test_exit_point_is_shortened_when_the_far_side_is_not_known(truth):
    g, _ = truth
    g = g.copy()
    for iy in range(g.h):                                      # room B not mapped yet beyond x = 4.6
        for ix in range(g.w):
            x, _y = g.to_world(ix, iy)
            if x > 4.6:
                g.set(ix, iy, G.UNKNOWN)
    blocked = G.blocked_mask(g, U["wall_clearance_m"], True)
    pts = [(2.0, 2.0), (4.15, 2.0)]                            # a path that just reaches past the door
    out, doors = align_path(g, blocked, pts, U)
    assert len(doors) == 1
    ext = out[doors[0]["index"] + 1]
    assert ext[0] <= 4.6 and not blocked[g.to_cell(*ext[:2])[1] * g.w + g.to_cell(*ext[:2])[0]]


# ---- flight: per-segment speed + align wait ------------------------------------------------------------------
DT = 0.05


def _flight(at=(2.0, 2.0)):
    px = Px4Mock(frames.enu_to_ned((at[0], at[1], 0.0)))
    f = Flight(px, SafetyFilter(), CFG)
    t = 0.0
    f.takeoff(t, 1.0)
    while not (f.mode == "takeoff" and f.done()):
        f.tick(t, DT); px.step(t, DT); t += DT
    return px, f, t


def test_flight_uses_the_segment_speed_and_waits_to_align():
    px, f, t = _flight()
    slow = U["door_cross_speed_mps"]
    app = (2.8, 2.0, None, U["door_align_tol_m"], "approach")
    path = [(2.0, 2.0), app, (4.0, 2.0, slow, None, "door"), (5.2, 2.0, slow, None, "exit")]
    f.follow(path, 1.0)
    prev, left_app_at = list(f.carrot), None
    max_slow = 0.0
    while not f.done():
        f.tick(t, DT); px.step(t, DT); t += DT
        step = math.hypot(f.carrot[0] - prev[0], f.carrot[1] - prev[1]) / DT
        if prev[0] >= 2.8 - 1e-9 and f.carrot[0] > 2.8 + 1e-9 and left_app_at is None:
            st = f.state()
            left_app_at = math.hypot(st.x - 2.8, st.y - 2.0)
        if prev[0] >= 2.8:
            max_slow = max(max_slow, step)
        prev = list(f.carrot)
        assert t < 120
    assert left_app_at is not None and left_app_at <= U["door_align_tol_m"]
    assert max_slow <= slow + 1e-6
    assert abs(f.state().x - 5.2) < U["arrive_tol_m"]


def test_flight_align_wait_is_capped():
    px, f, t = _flight()
    path = [(2.0, 2.0), (2.8, 2.0, None, 1e-9, "approach"), (3.2, 2.0, 0.25, None, "door")]   # tolerance never met
    f.follow(path, 1.0)
    t0 = t
    while f.carrot[0] <= 2.8 + 1e-9:
        f.tick(t, DT); px.step(t, DT); t += DT
        assert t - t0 < 60
    assert any(e[1] == "align_timeout" for e in f.events)


# ---- mission uses it only with the flag ---------------------------------------------------------------------
def _mission(overrides):
    from skyfetch_core.mission import Mission
    px, f, _ = _flight()
    return Mission(f, f.safety, CFG, G.truth_grid(RES), overrides=overrides)


def test_mission_door_alignment_is_behind_the_flag():
    off = _mission(None)
    assert off._fly_to((6.0, 2.0))
    assert all(len(p) == 2 or p[2] is None for p in off.f.path)
    on = _mission({"door_align_crossing": True})
    assert on._fly_to((6.0, 2.0))
    assert any(len(p) > 2 and p[2] == U["door_cross_speed_mps"] for p in on.f.path)


# ---- the S3 doorway check route ----------------------------------------------------------------------------
def test_doorway_route_crosses_every_door_both_ways_inside_the_geofence(truth):
    g, blocked = truth
    legs = doorway_route(g, blocked, U)
    seen = {}
    for leg in legs:
        assert len(leg["doors"]) == 1, leg["label"]
        d = leg["doors"][0]
        seen.setdefault(d["name"], set()).add(d["direction"])
        for p in leg["pts"]:
            assert 0.5 <= p[0] <= 7.5 and 0.5 <= p[1] <= 7.5
            assert W.dist_to_walls(p[0], p[1]) >= U["wall_clearance_m"] - 0.06 or W.in_door_zone(p[0], p[1])
    assert set(seen) == set(W.DOORS) and all(len(v) == 2 for v in seen.values())
    assert [r for r in ROUTE_ROOMS][0] == ROUTE_ROOMS[-1] == "A"


def test_mock_sim_passes_the_flag_to_the_mission():
    """The mock passed `overrides` only to the hexapod machine, so door_align_crossing could not turn on in the mock."""
    from skyfetch_mock.sim import MockSim
    assert MockSim([], None, overrides={"door_align_crossing": True}).mission.door_align is True
    assert MockSim([], None).mission.door_align is False



def test_one_door_detected_twice_is_crossed_once(truth, monkeypatch):
    """S3 explore run 1 (INC-2026-12-20-07): on the SLAM map one path found door C-D twice, centres (4.14, 6.02) and
    (4.04, 6.05) (logged). The rebuilt path exited into D, flew BACK through the door on an unaligned planner leg to
    the second 'door' approach, and crossed again: 0.21 m off-centre, 0.021 m prop gap. Detections closer than half
    door_narrow_m are one door."""
    import skyfetch_core.doors as D
    g, blocked = truth
    logged = [D.Doorway((4.14, 6.02), (-1.0, 0.0), 1.0), D.Doorway((4.04, 6.05), (-1.0, 0.0), 0.98)]
    monkeypatch.setattr(D, "_detect", lambda grid, pts, narrow: list(logged))
    why = []
    out, info = D.align_path(g, blocked, [(6.0, 6.0), (2.0, 6.0)], U, report=why)
    assert len(info) == 1 and why == []
    xs = [p[0] for p in out]
    assert sum(1 for a, b in zip(xs, xs[1:]) if (a - 4.0) * (b - 4.0) < 0) == 1, out
    c = info[0]["centre"]
    assert abs(c[1] - 6.035) < 1e-6                      # merged: mean of the detections
    for p in out:                                         # and nothing behind the exit point is re-entered
        assert not (p[0] > 4.0 and out.index(p) > info[0]["index"])



def test_a_door_that_cannot_be_aligned_is_reported(truth, monkeypatch):
    import skyfetch_core.doors as D
    g, blocked = truth
    monkeypatch.setattr(D, "_detect", lambda grid, pts, narrow: [D.Doorway((4.0, 3.9), (1.0, 0.0), 1.0)])  # in a wall
    why = []
    out, info = D.align_path(g, blocked, [(2.0, 2.0), (6.0, 2.0)], U, report=why)
    assert info == [] and len(why) == 1 and [p[:2] for p in out] == [(2.0, 2.0), (6.0, 2.0)]
