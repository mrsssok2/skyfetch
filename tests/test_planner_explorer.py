import math

from skyfetch_core import grid as G
from skyfetch_core import world_spec as W
from skyfetch_core.camera import Camera
from skyfetch_core.explorer import Explorer
from skyfetch_core.planner import path_length, plan


def test_truth_grid_doors_passable_for_the_drone():
    g = G.truth_grid()
    for a, b in [((1, 1), (6, 2)), ((6, 2), (6, 6)), ((6, 6), (2, 6)), ((2, 6), (2, 2))]:
        pts = plan(g, a, b, 0.45)
        assert pts is not None, (a, b)
        for p, q in zip(pts, pts[1:]):                     # every segment keeps the x500 off the walls
            for i in range(21):
                x, y = p[0] + (q[0] - p[0]) * i / 20, p[1] + (q[1] - p[1]) * i / 20
                assert W.dist_to_walls(x, y) >= W.UAV_RADIUS_M, (x, y)


def test_hexapod_keepout_forces_detour_around_home():
    g = G.truth_grid()
    direct = plan(g, (1, 1), (2, 6), 0.45)
    around = plan(g, (1, 1), (2, 6), 0.45, discs=[(W.HOME[0], W.HOME[1], 1.65)])
    assert around is not None and path_length(around) > path_length(direct) + 2.0
    for p in around:
        assert math.hypot(p[0] - W.HOME[0], p[1] - W.HOME[1]) >= 1.6


def test_explorer_prefers_views_then_frontiers_then_done():
    g = G.truth_grid()
    e = Explorer(Camera(), 1.0)
    b = G.blocked_mask(g, 0.45)
    goal = e.next_goal(g, b, set(), (1.0, 1.0))
    assert goal and goal[0] == "view"
    all_free = {k for k, v in enumerate(g.cells) if v == G.FREE}
    assert e.next_goal(g, b, all_free, (1.0, 1.0)) is None             # everything seen, nothing unknown
    unk = G.Grid(g.w, g.h, g.res, g.origin)                            # nothing known except a free patch
    for iy in range(8, 14):
        for ix in range(8, 14):
            unk.set(ix, iy, G.FREE)
    bu = G.blocked_mask(unk, 0.1)
    goal = e.next_goal(unk, bu, {k for k, v in enumerate(unk.cells) if v == G.FREE}, unk.to_world(10, 10))
    assert goal and goal[0] == "frontier"
