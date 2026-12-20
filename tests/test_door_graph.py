"""Flag door_passage_edges (user 2026-12-20, option c after explore run 6 / INC-2026-12-20-13): a door is a passage
edge from its approach point to its exit point, flown in the door-crossing mode. Open space keeps the 0.53 m
surface clearance everywhere (NO reduced clearance, no throat carving); door throats are blocked for open-space
planning, so a door can only be passed through its edge."""
import json
import math
from pathlib import Path

import pytest

from skyfetch_core import grid as G
from skyfetch_core import world_spec as W
from skyfetch_core.config import load_yaml
from skyfetch_core.door_graph import find_doors, open_space_mask, plan_through_doors, portals

CFG = load_yaml("mission.yaml")
U = CFG["uav"]
DATA = Path(__file__).parent / "data"
ROOM = {"A": (2.0, 2.0), "B": (6.0, 2.0), "C": (6.0, 6.0), "D": (2.0, 6.0)}
DOOR_BETWEEN = {frozenset("AB"): "A-B", frozenset("BC"): "B-C", frozenset("CD"): "C-D", frozenset("DA"): "D-A"}


def _grid(m):
    g = G.Grid(m["w"], m["h"], m["res"], tuple(m["origin"]))
    g.cells = list(m["cells"])
    return g


def _coarse_from(fine):
    from skyfetch_core.occupancy import fill_grid
    g = G.truth_grid(0.1)
    vals = [100 if v == G.OCC else (0 if v == G.FREE else -1) for v in fine.cells]
    return fill_grid(g, vals, fine.w, fine.h, fine.res, fine.origin)


def _maps(which):
    if which == "truth":
        return G.truth_grid(0.1), G.truth_grid(0.05)
    if which == "run3":
        f = _grid(json.loads((DATA / "s3_run3_map_0.05.json").read_text()))
        return _coarse_from(f), f
    d = json.loads((DATA / "s3_run6_no_path_home.json").read_text())
    return _grid(d["mission"]), _grid(d["doors"])


def _surface_no_carving(g):
    return G.blocked_mask_surface(g, U["wall_surface_clearance_m"], U["wall_clearance_m"], 0.0, True)


def _true_door(c):
    return min(W.DOORS, key=lambda n: math.dist(W.door_centre(n), c))


@pytest.mark.parametrize("which", ["truth", "run3", "run6"])
def test_finds_the_doors_in_the_whole_map(which):
    g, f = _maps(which)
    doors = find_doors(f, U)
    names = sorted(_true_door(d.centre) for d in doors)
    expect = {"truth": ["A-B", "B-C", "C-D", "D-A"], "run3": ["A-B", "B-C", "C-D", "D-A"],
              "run6": ["A-B", "B-C", "D-A"]}[which]          # run 6 never mapped C-D (all unknown around it)
    assert names == expect, names
    for d in doors:
        c, n = W.door_centre(_true_door(d.centre)), d.normal
        lat = abs(-(d.centre[0] - c[0]) * n[1] + (d.centre[1] - c[1]) * n[0])
        # run 3's map was shifted by SLAM scan matching (INC-12): its planning-time door centres were 0.02-0.08 m
        # off (explore run 3 results); the live scan measures the door before every crossing
        assert lat <= (0.08 if which == "run3" else 0.06) and math.dist(d.centre, c) <= 0.15, (which, d)


def test_open_space_mask_has_no_reduced_clearance_and_blocks_throats():
    g, f = _maps("truth")
    doors = find_doors(f, U)
    b = open_space_mask(g, _surface_no_carving(g), doors)
    s = U["wall_surface_clearance_m"]
    for k, blk in enumerate(b):
        if not blk:
            x, y = g.to_world(k % g.w, k // g.w)
            assert W.dist_to_walls(x, y) >= s - g.res / 2 - 1e-9, (x, y)
    for d in doors:
        ix, iy = g.to_cell(*d.centre)
        assert b[iy * g.w + ix]


def test_run6_home_is_reachable_through_the_door_edge():
    """INC-2026-12-20-13: on this map the planner found no path home (A-B / B-C throats closed). With door edges
    the path goes room B -> A-B approach -> door -> exit -> pad, every open-space leg on the 0.53 m mask."""
    d = json.loads((DATA / "s3_run6_no_path_home.json").read_text())
    g, f = _grid(d["mission"]), _grid(d["doors"])
    doors = find_doors(f, U)
    b = open_space_mask(g, _surface_no_carving(g), doors)
    ps = portals(g, b, doors, U)
    wps, used = plan_through_doors(g, b, tuple(d["xy"]), W.PAD, ps, U)
    assert wps is not None
    assert [_true_door(u["centre"]) for u in used] == ["A-B"]
    tags = [w[4] if len(w) > 4 else None for w in wps]
    i = tags.index("approach")
    assert tags[i:i + 3] == ["approach", "door", "exit"]
    assert wps[i][5]["normal"][0] < -0.9                      # B -> A: travelling -x
    # open-space legs: every segment not part of the door edge stays on the open-space mask
    for k in range(len(wps) - 1):
        if tags[k] in ("approach", "door"):
            continue
        assert G.line_clear(g, b, wps[k][:2], wps[k + 1][:2]), (wps[k], wps[k + 1])
    assert math.dist(wps[-1][:2], W.PAD) < 0.15


@pytest.mark.parametrize("which", ["truth", "run3", "run6"])
def test_every_room_pair_is_plannable_both_ways(which):
    g, f = _maps(which)
    doors = find_doors(f, U)
    b = open_space_mask(g, _surface_no_carving(g), doors)
    ps = portals(g, b, doors, U)
    for a, z in (("A", "B"), ("B", "C"), ("C", "D"), ("D", "A")):
        for s, e in ((a, z), (z, a)):
            wps, used = plan_through_doors(g, b, ROOM[s], ROOM[e], ps, U)
            assert wps is not None, (which, s, e)
            want = [DOOR_BETWEEN[frozenset(s + e)]]
            if which == "run6" and want == ["C-D"]:          # C-D unmapped in run 6: the long way round
                want = ["B-C", "A-B", "D-A"] if s == "C" else ["D-A", "A-B", "B-C"]
            assert [_true_door(u["centre"]) for u in used] == want, (which, s, e, used)


def test_closed_doors_have_no_edge():
    g, f = _maps("truth")
    doors = find_doors(f, U)
    b = open_space_mask(g, _surface_no_carving(g), doors)
    ab = [d for d in doors if _true_door(d.centre) == "A-B"][0]
    ps = portals(g, b, doors, U, closed=[ab.centre])
    wps, used = plan_through_doors(g, b, ROOM["A"], ROOM["B"], ps, U)
    assert wps is not None and [_true_door(u["centre"]) for u in used] == ["D-A", "C-D", "B-C"]


def test_unmapped_far_side_gives_no_edge():
    g, f = _maps("truth")
    for gg in (g, f):                                         # room B unknown
        for k in range(len(gg.cells)):
            x, y = gg.to_world(k % gg.w, k // gg.w)
            if x > 4.06 and y < 3.95:
                gg.cells[k] = G.UNKNOWN
    doors = find_doors(f, U)
    b = open_space_mask(g, _surface_no_carving(g), doors)
    ps = portals(g, b, doors, U)
    assert all(_true_door(p["centre"]) != "A-B" for p in ps)


def test_explorer_reaches_goals_behind_a_door_edge():
    g, f = _maps("run6")
    doors = find_doors(f, U)
    b = open_space_mask(g, _surface_no_carving(g), doors)
    ps = portals(g, b, doors, U)
    from skyfetch_core.door_graph import portal_links
    start = g.to_cell(5.42, 2.99)
    plain = G.dijkstra(g, b, start)
    linked = G.dijkstra(g, b, start, portal_links(g, ps))
    pad = g.to_cell(*W.PAD)
    assert pad[1] * g.w + pad[0] not in plain and pad[1] * g.w + pad[0] in linked


def test_mission_uses_door_edges_with_the_flag():
    from skyfetch_core import frames
    from skyfetch_core.flight import Flight
    from skyfetch_core.mission import Mission
    from skyfetch_core.px4_mock import Px4Mock
    from skyfetch_core.safety import SafetyFilter
    g, f = _maps("run6")
    fl = Flight(Px4Mock(frames.enu_to_ned((5.42, 2.99, 1.0))), SafetyFilter(), CFG)
    on = {"door_align_crossing": True, "surface_clearance_planning": True, "door_passage_edges": True}
    m = Mission(fl, fl.safety, CFG, g, overrides=on)
    m.door_map = f
    assert m._fly_to(W.PAD)
    crossed = [tuple(map(float, e[2].split(","))) for e in m.events if e[1] == "door_crossing"]
    assert [_true_door(c) for c in crossed] == ["A-B"]
    tags = [w[4] for w in m.f.path if len(w) > 4]
    assert tags == ["approach", "door", "exit"]
    off = Mission(fl, fl.safety, CFG, g, overrides={k: (k != "door_passage_edges") for k in on})
    off.door_map = f
    assert not off._fly_to(W.PAD)                              # explore run 6: no path home without door edges


def test_door_cache_follows_in_place_map_updates():
    """The mock's lidar writes map cells in place: the door list must still refresh (first mock run: stale cache,
    no doors, search ended in room A)."""
    from skyfetch_core import frames
    from skyfetch_core.flight import Flight
    from skyfetch_core.mission import Mission
    from skyfetch_core.px4_mock import Px4Mock
    from skyfetch_core.safety import SafetyFilter
    t0 = G.truth_grid(0.1)
    g = G.Grid(t0.w, t0.h, t0.res, t0.origin)
    fl = Flight(Px4Mock(frames.enu_to_ned((2.0, 2.0, 1.0))), SafetyFilter(), CFG)
    m = Mission(fl, fl.safety, CFG, g, overrides={"door_passage_edges": True})
    assert m.doors() == []
    t = G.truth_grid(0.1)
    for k, v in enumerate(t.cells):
        g.cells[k] = v                                        # in place
    assert len(m.doors()) == 4


# ---- explore run 7 (INC-2026-12-20-14): start inside the clearance band ------------------------------------------
def _run7():
    d = json.loads((DATA / "s3_run7_no_path_home.json").read_text())
    return d, _grid(d["mission"]), _grid(d["doors"])


def test_run7_home_is_reachable_from_a_start_inside_the_clearance_band():
    """The LOOK turn drifted the drone to (2.32, 4.56), inside the 0.53 m band next to door D-A; A* could not leave
    the start cell (7 of 8 neighbours blocked) -> explorer 'done' and no path home. Now: a straight escape to the
    nearest passable cell (0.111 m here), then the plan."""
    d, g, f = _run7()
    doors = find_doors(f, U)
    b = open_space_mask(g, _surface_no_carving(g), doors)
    ps = portals(g, b, doors, U)
    xy = tuple(d["xy"])
    ix, iy = g.to_cell(*xy)
    assert b[iy * g.w + ix]                                   # the start really is inside the band
    wps, used = plan_through_doors(g, b, xy, W.PAD, ps, U)
    assert wps is not None and [_true_door(u["centre"]) for u in used] == ["D-A"]
    assert wps[0][:2] == xy
    esc = wps[1][:2]
    ex, ey = g.to_cell(*esc)
    assert not b[ey * g.w + ex] and math.dist(esc, xy) <= U["start_escape_max_m"] + 1e-9


def test_escape_is_refused_when_too_far_or_through_a_wall():
    from skyfetch_core.door_graph import escape_start
    g, _ = _maps("truth")
    b = _surface_no_carving(g)
    assert escape_start(g, b, (2.0, 0.2), U) is None                   # 0.33 m from passable: more than 0.3 m
    p = escape_start(g, b, (2.0, 0.35), U)                             # 0.18 m to passable
    assert p is not None and p[1] > 0.35
    occ = [v == G.OCC for v in g.cells]
    assert all(not occ[g.to_cell(2.0, 0.35 + (p[1] - 0.35) * k / 10)[1] * g.w + g.to_cell(2.0, 0.35)[0]]
               for k in range(11))
    # a passable cell exists 0.2 m away but only through the wall (other side of the A-B wall): refused
    b2 = list(b)
    for k in range(len(b2)):
        x, y = g.to_world(k % g.w, k // g.w)
        if x < 4.0:
            b2[k] = True
    q = escape_start(g, b2, (3.6, 3.0), U)
    assert q is None or q[0] < 4.0


def test_explorer_finds_goals_from_a_start_inside_the_band():
    from skyfetch_core import frames
    from skyfetch_core.flight import Flight
    from skyfetch_core.mission import Mission
    from skyfetch_core.px4_mock import Px4Mock
    from skyfetch_core.safety import SafetyFilter
    d, g, f = _run7()
    fl = Flight(Px4Mock(frames.enu_to_ned((d["xy"][0], d["xy"][1], 1.0))), SafetyFilter(), CFG)
    on = {"door_align_crossing": True, "surface_clearance_planning": True, "door_passage_edges": True}
    m = Mission(fl, fl.safety, CFG, g, overrides=on)
    m.door_map = f
    assert m._explore_goal(fl.state().xy) is not None
    assert m._fly_to(W.PAD)
