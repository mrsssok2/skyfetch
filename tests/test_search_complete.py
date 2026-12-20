"""The mission never claims NOT_FOUND while the search is incomplete (user 2026-12-20, INC-2026-12-20-15: explore
runs 5 and 7 reported NOT_FOUND with frontiers left and room C at 54-63 %). Complete = no frontier cell inside the
geofence AND every room interior (inset search_room_inset_m) camera-seen >= search_room_min_seen_frac. Otherwise
the result is SEARCH_INCOMPLETE with the unreached rooms. Door candidates outside the geofence are ignored."""
import json
from pathlib import Path

from skyfetch_core import frames
from skyfetch_core import grid as G
from skyfetch_core import world_spec as W
from skyfetch_core.config import load_yaml
from skyfetch_core.flight import Flight
from skyfetch_core.mission import NOT_FOUND, SEARCH_INCOMPLETE, Mission
from skyfetch_core.px4_mock import Px4Mock
from skyfetch_core.safety import SafetyFilter

CFG = load_yaml("mission.yaml")
U = CFG["uav"]
DATA = Path(__file__).parent / "data"
ON = {"door_align_crossing": True, "surface_clearance_planning": True, "door_passage_edges": True}


def _mission(g, xy=(1.0, 1.0), overrides=ON):
    fl = Flight(Px4Mock(frames.enu_to_ned((xy[0], xy[1], 1.0))), SafetyFilter(), CFG)
    m = Mission(fl, fl.safety, CFG, g, overrides=overrides)
    m.ask = {"class": "can", "color": "red"}
    return m


def _room_cells(g, rooms):
    inset = U["search_room_inset_m"]
    out = set()
    for r in rooms:
        x0, x1, y0, y1 = W.ROOMS[r]
        for k in range(len(g.cells)):
            x, y = g.to_world(k % g.w, k // g.w)
            if x0 + inset <= x <= x1 - inset and y0 + inset <= y <= y1 - inset:
                out.add(k)
    return out


def _grid(m):
    g = G.Grid(m["w"], m["h"], m["res"], tuple(m["origin"]))
    g.cells = list(m["cells"])
    return g


def test_complete_search_reports_not_found():
    g = G.truth_grid(0.1)
    m = _mission(g)
    m.seen = _room_cells(g, "ABCD")
    ok, rooms, nfr = m.search_status()
    assert ok and rooms == [] and nfr == 0
    m._end_search(NOT_FOUND, "no reachable goal")
    assert m.result == NOT_FOUND


def test_unseen_room_gives_search_incomplete_never_not_found():
    g = G.truth_grid(0.1)
    m = _mission(g)
    m.seen = _room_cells(g, "ABD")                            # room C never seen by the camera
    m._end_search(NOT_FOUND, "no reachable goal")
    assert m.result == SEARCH_INCOMPLETE and m.unreached_rooms == ["C"]
    ev = [e for e in m.events if e[1] == "search_incomplete"]
    assert ev and "rooms=C" in ev[0][2] and "no reachable goal" in ev[0][2]


def test_run7_map_frontiers_left_give_search_incomplete():
    """Explore run 7's map at the end of its 'search': 93 frontier cells inside the geofence, room C partly
    unknown. Even with every room interior marked seen, the result must not be NOT_FOUND."""
    d = json.loads((DATA / "s3_run7_no_path_home.json").read_text())
    g = _grid(d["mission"])
    m = _mission(g, tuple(d["xy"]))
    m.seen = _room_cells(g, "ABCD")
    ok, rooms, nfr = m.search_status()
    assert not ok and nfr > 0 and "C" in rooms
    m._end_search(NOT_FOUND, "no reachable goal")
    assert m.result == SEARCH_INCOMPLETE


def test_timeout_and_plan_failures_and_landing_never_claim_not_found_when_incomplete():
    g = G.truth_grid(0.1)
    for why in ("explore_timeout", "plan failures"):
        m = _mission(g)
        m.seen = _room_cells(g, "AB")
        m._end_search(NOT_FOUND, why)
        assert m.result == SEARCH_INCOMPLETE and m.unreached_rooms == ["C", "D"]
    m = _mission(g)                                           # landed with no result yet (e.g. a safety landing)
    m.seen = _room_cells(g, "A")
    m.result, m.after_land = None, "done"
    m._after_landed()
    assert m.result == SEARCH_INCOMPLETE


def test_explore_plan_with_no_goal_uses_the_check():
    d = json.loads((DATA / "s3_run7_no_path_home.json").read_text())
    g = _grid(d["mission"])
    m = _mission(g, tuple(d["xy"]))
    m.door_map = _grid(d["doors"])
    m.explorer.next_goal = lambda *a, **k: None               # the explorer finds nothing reachable
    m.t, m.explore_t0 = 100.0, 50.0
    m._s_explore_plan(m.f.state())
    assert m.result == SEARCH_INCOMPLETE


def test_door_candidates_outside_the_geofence_are_ignored():
    d = json.loads((DATA / "s3_run7_no_path_home.json").read_text())
    g, f = _grid(d["mission"]), _grid(d["doors"])
    m = _mission(g, tuple(d["xy"]))
    m.door_map = f
    from skyfetch_core.door_graph import find_doors
    raw = find_doors(f, U)
    assert any(dd.centre[1] < 0.0 for dd in raw)               # the false south-wall door is in the raw list
    kept = m.doors()
    assert all(0.0 < dd.centre[1] < 8.0 and 0.0 < dd.centre[0] < 8.0 for dd in kept)
    assert len(kept) == len(raw) - 1
    t = _mission(G.truth_grid(0.1))
    t.door_map = G.truth_grid(0.05)
    assert len(t.doors()) == 4
