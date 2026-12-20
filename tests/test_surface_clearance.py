"""Open-space planning keeps its clearance from the wall SURFACE (user 2026-12-20, after a 0.055 m prop-wall near-miss
along room C's north wall in S3 explore run 3). Flag surface_clearance_planning (default off).

  wall_surface_clearance_m = 0.38 m x500 half-span + 0.15 m tracking margin (cross-track p99 in explore run 3, ulog,
  n = 3037, max 0.216 m) is kept from the nearest occupied cell's EDGE (point-to-square distance), not its centre.
  Narrow gaps (doors: occupied on two opposite sides within door_narrow_m) keep the old clearance in their throat so
  they stay plannable; they are flown in the door-crossing mode (doors.align_path).
"""
import json
import math
from pathlib import Path

import pytest

from skyfetch_core import grid as G
from skyfetch_core import world_spec as W
from skyfetch_core.config import load_yaml
from skyfetch_core.doors import align_path
from skyfetch_core.planner import plan

CFG = load_yaml("mission.yaml")
U = CFG["uav"]
ROOM_PT = {"A": (2.0, 2.0), "B": (6.0, 2.0), "C": (6.0, 6.0), "D": (2.0, 6.0)}
PAIRS = [("A", "B"), ("B", "C"), ("C", "D"), ("D", "A")]
DOOR_OF = {("A", "B"): "A-B", ("B", "C"): "B-C", ("C", "D"): "C-D", ("D", "A"): "D-A"}


def _surface_mask(g):
    return G.blocked_mask_surface(g, U["wall_surface_clearance_m"], U["wall_clearance_m"], U["door_narrow_m"], True)


def _run3_map():
    d = json.loads((Path(__file__).parent / "data" / "s3_run3_map_0.1.json").read_text())
    g = G.Grid(d["w"], d["h"], d["res"], tuple(d["origin"]))
    g.cells = list(d["cells"])
    return g


def _edge_dist(g, x, y):
    """Distance from (x, y) to the nearest occupied cell's square."""
    best = math.inf
    for k, v in enumerate(g.cells):
        if v == G.OCC:
            cx, cy = g.to_world(k % g.w, k // g.w)
            dx = max(abs(x - cx) - g.res / 2, 0.0)
            dy = max(abs(y - cy) - g.res / 2, 0.0)
            best = min(best, math.hypot(dx, dy))
    return best


def _in_any_door_zone(x, y, pad=0.0):
    for n in W.DOORS:
        x0, x1, y0, y1 = W.door_zone(n)
        if x0 - pad <= x <= x1 + pad and y0 - pad <= y <= y1 + pad:
            return True
    return False


@pytest.mark.parametrize("res", [0.1, 0.05])
def test_open_space_keeps_the_clearance_from_the_wall_surface(res):
    g = G.truth_grid(res)
    b = _surface_mask(g)
    s = U["wall_surface_clearance_m"]
    for k, blk in enumerate(b):
        if blk:
            continue
        x, y = g.to_world(k % g.w, k // g.w)
        if _in_any_door_zone(x, y):
            continue                                        # door throats: door-crossing mode
        assert W.dist_to_walls(x, y) >= s - res / 2 - 1e-9, (x, y, W.dist_to_walls(x, y))


def test_mask_distance_is_to_the_cell_edge_on_the_real_slam_map():
    g = _run3_map()
    b = _surface_mask(g)
    s = U["wall_surface_clearance_m"]
    for k in range(0, len(b), 7):                           # sample (the exact check is O(cells^2))
        if b[k]:
            continue
        x, y = g.to_world(k % g.w, k // g.w)
        if _in_any_door_zone(x, y, 0.1):
            continue
        assert _edge_dist(g, x, y) >= s - 1e-9, (x, y)


def test_the_run3_near_miss_point_is_not_plannable_any_more():
    g = _run3_map()
    for b, plannable in ((G.blocked_mask(g, U["wall_clearance_m"], True), True), (_surface_mask(g), False)):
        ix, iy = g.to_cell(5.33, 7.565)
        assert (not b[iy * g.w + ix]) is plannable


def test_carved_throat_cells_are_only_in_doors():
    g = G.truth_grid(0.1)
    strict = _surface_mask(g)
    plain = G.blocked_mask_surface(g, U["wall_surface_clearance_m"], U["wall_clearance_m"], 0.0, True)   # no carving
    for k, (a, p) in enumerate(zip(strict, plain)):
        if p and not a:
            x, y = g.to_world(k % g.w, k // g.w)
            assert _in_any_door_zone(x, y), (x, y)


@pytest.mark.parametrize("which", ["truth_0.1", "truth_0.05", "slam_run3"])
def test_every_door_stays_plannable_both_ways_in_door_crossing_mode(which):
    g = {"truth_0.1": lambda: G.truth_grid(0.1), "truth_0.05": lambda: G.truth_grid(0.05), "slam_run3": _run3_map}[which]()
    b = _surface_mask(g)
    old = G.blocked_mask(g, U["wall_clearance_m"], True)
    for r1, r2 in PAIRS:
        for a, z in ((r1, r2), (r2, r1)):
            pts = plan(g, ROOM_PT[a], ROOM_PT[z], U["wall_clearance_m"], blocked=b)
            assert pts is not None, (which, a, z)
            why = []
            out, info = align_path(g, b, pts, U, report=why)
            assert why == [] and len(info) == 1 and not info[0].get("truncated"), (which, a, z, why, info)
            # the door (centre + normal) found on the map is the same as with the old mask: door handling unchanged
            _, info_old = align_path(g, old, plan(g, ROOM_PT[a], ROOM_PT[z], U["wall_clearance_m"], blocked=old), U)
            assert info[0]["centre"] == info_old[0]["centre"], (which, a, z)
            c, n = W.door_centre(DOOR_OF[(r1, r2)]), info[0]["normal"]
            dx, dy = info[0]["centre"][0] - c[0], info[0]["centre"][1] - c[1]
            assert abs(-dx * n[1] + dy * n[0]) <= 0.06, (which, a, z, info[0]["centre"])   # lateral (live scan refines)


def test_flag_is_off_by_default_and_switches_the_mission_mask():
    from skyfetch_core import frames
    from skyfetch_core.flight import Flight
    from skyfetch_core.mission import Mission
    from skyfetch_core.px4_mock import Px4Mock
    from skyfetch_core.safety import SafetyFilter
    g = G.truth_grid()
    f = Flight(Px4Mock(frames.enu_to_ned((2.0, 2.0, 0.0))), SafetyFilter(), CFG)
    off = Mission(f, f.safety, CFG, g)
    assert off.blocked() == G.blocked_mask(g, U["wall_clearance_m"], True, off._discs())
    on = Mission(f, f.safety, CFG, g, overrides={"surface_clearance_planning": True})
    assert on.blocked() == _surface_mask(g)
