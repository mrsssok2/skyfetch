"""S4 low-obstacle layer (flag low_obstacle_layer; user 2026-12-21): anything between the floor and the lidar plane
seen by the depth camera is marked in the planning map. The 2D lidar (plane ~1.15 m) never sees the 0.925 m chair."""
import math

import numpy as np
import pytest

from skyfetch_core import depth_sim as D
from skyfetch_core import grid as G
from skyfetch_core import low_obstacles as L
from skyfetch_core.camera import Camera
from skyfetch_core.config import load_yaml

CFG = load_yaml("mission.yaml")
CC = CFG["camera"]
CAM = Camera(CC["width"], CC["height"], CC["hfov_rad"], CC["pitch_down_rad"], CC["range_m"], tuple(CC["mount_xyz"]))
U = CFG["uav"]
CHAIR = {"class": "chair", "x": 3.2, "y": 4.9}
LOWEST = 1.0 - U["low_obstacle_gear_m"]          # the drone's lowest point when flying at 1.0 m


def _layer():
    t = G.truth_grid(0.1)
    return L.LowObstacleLayer(G.Grid(t.w, t.h, t.res, t.origin), U)


def _look(layer, objs, poses, tilt=(0.0, 0.0)):
    boxes = D.wall_boxes() + [b for o in objs for b in D.object_boxes(o)]
    for i, (x, y, yaw) in enumerate(poses):
        dep = D.render(CAM, (x, y, 1.0), yaw, boxes, tilt)
        layer.update(float(i), dep, CAM, (x, y, 1.0, yaw))


def _marked_near(layer, x, y, r, cells=None):
    g = layer.grid
    cells = layer.occupied() if cells is None else cells
    return [(round(g.to_world(k % g.w, k // g.w)[0], 2), round(g.to_world(k % g.w, k // g.w)[1], 2))
            for k in cells if math.hypot(g.to_world(k % g.w, k // g.w)[0] - x, g.to_world(k % g.w, k // g.w)[1] - y) <= r]


def test_the_chair_is_marked_from_a_normal_flight_view():
    lay = _layer()
    _look(lay, [CHAIR], [(1.6, 4.9, 0.0), (1.7, 4.95, 0.0), (1.8, 5.0, -0.1)])
    near = _marked_near(lay, 3.2, 4.9, 0.35)
    assert len(near) >= 4, near
    # the part that would hit the gear is seen (stride 4 px skips the top few cm of the 4 cm thick back: max ~0.84)
    assert LOWEST < max(lay.height[k] for k in lay.occupied()) <= 0.925 + 0.02


@pytest.mark.parametrize("h", [LOWEST + 0.02, 0.9, 1.1])
def test_any_object_taller_than_the_drones_lowest_point_is_marked(h):
    lay = _layer()
    box = {"class": "x", "x": 2.8, "y": 2.0}
    boxes = D.wall_boxes() + [(2.7, 2.9, 1.9, 2.1, 0.0, h)]
    for i, (x, y, yaw) in enumerate([(1.0, 2.0, 0.0), (1.1, 2.05, 0.0)]):
        lay.update(float(i), D.render(CAM, (x, y, 1.0), yaw, boxes), CAM, (x, y, 1.0, yaw))
    assert _marked_near(lay, box["x"], box["y"], 0.2)


def test_small_floor_objects_are_marked_too_but_the_floor_is_not_even_when_tilted():
    lay = _layer()
    objs = [{"class": "small_box", "x": 3.0, "y": 2.0}]
    for tilt in ((0.0, 0.0), (0.06, -0.08), (-0.05, 0.09)):         # up to ~5 deg roll / pitch (accelerating)
        _look(lay, objs, [(1.6, 2.0, 0.0), (1.65, 2.02, 0.0)], tilt)
    assert _marked_near(lay, 3.0, 2.0, 0.15, lay.recorded())          # recorded (it does not block: 5 cm)
    # nothing recorded on open floor: every recorded cell is the small box, a wall or within 0.15 m of one
    walls = G.truth_grid(0.1)
    for (x, y) in _marked_near(lay, 2.0, 2.0, 1.9, lay.recorded()):
        near_wall = any(walls.get(*walls.to_cell(x + dx, y + dy)) == G.OCC
                        for dx in (-0.15, 0, 0.15) for dy in (-0.15, 0, 0.15))
        assert near_wall or math.hypot(x - 3.0, y - 2.0) <= 0.15, (x, y)


def test_a_removed_obstacle_is_cleared_when_seen_through():
    lay = _layer()
    _look(lay, [CHAIR], [(1.6, 4.9, 0.0), (1.7, 4.95, 0.0)])
    assert _marked_near(lay, 3.2, 4.9, 0.35)
    _look(lay, [], [(1.6, 4.9, 0.0), (1.7, 4.95, 0.0), (1.65, 4.9, 0.0)])       # the chair is gone
    assert not _marked_near(lay, 3.2, 4.9, 0.35)


def test_planning_blocks_the_chair_with_the_flag_and_not_without():
    from skyfetch_core import frames
    from skyfetch_core.flight import Flight
    from skyfetch_core.mission import Mission
    from skyfetch_core.px4_mock import Px4Mock
    from skyfetch_core.safety import SafetyFilter
    g = G.truth_grid(0.1)
    fl = Flight(Px4Mock(frames.enu_to_ned((1.6, 4.9, 1.0))), SafetyFilter(), CFG)
    on = Mission(fl, fl.safety, CFG, g, overrides={"low_obstacle_layer": True})
    boxes = D.wall_boxes() + D.object_boxes(CHAIR)
    for i, (x, y, yaw) in enumerate([(1.6, 4.9, 0.0), (1.7, 4.95, 0.0)]):
        on.on_depth(float(i), D.render(CAM, (x, y, 1.0), yaw, boxes), (x, y, 1.0, yaw))
    k = g.to_cell(3.2, 4.9)
    assert on.blocked()[k[1] * g.w + k[0]]
    off = Mission(fl, fl.safety, CFG, g)
    assert not off.blocked()[k[1] * g.w + k[0]]


def _mock_track(flags, chair_xy):
    import skyfetch_mock.sim as S
    track = []
    orig_step = S.MockSim.step

    def step(self):
        orig_step(self)
        st = self.flight.state()
        if st.z > 0.3:
            track.append((st.x, st.y))
    S.MockSim.step = step
    try:
        sc = {"id": "t", "ask": {"class": "can", "color": "red"}, "target": None,
              "distractors": [{"class": "chair", "color": None, "x": chair_xy[0], "y": chair_xy[1], "yaw_deg": 0}],
              "expect": "NOT_FOUND"}
        r = S.run_mission(sc, overrides=flags)
    finally:
        S.MockSim.step = orig_step
    return r, track


def _dist_to_chair(p, c, min_top=0.0):
    """Horizontal distance from p to the chair parts whose top is >= min_top (0: the whole footprint)."""
    best = math.inf
    for (sx, sy, sz), (px, py, pz) in D.CHAIR_PARTS:
        if pz + sz / 2 < min_top:
            continue
        dx = max(abs(p[0] - (c[0] + px)) - sx / 2, 0.0)
        dy = max(abs(p[1] - (c[1] + py)) - sy / 2, 0.0)
        best = min(best, math.hypot(dx, dy))
    return best


def test_mock_mission_never_flies_over_the_chair_with_the_layer():
    """MOCK. The chair stands on the path the drone flies with the S3 flags (room A, (2.3, 1.45)). Layer off: the
    drone passes over the chair (the lidar cannot see it). Layer on: its centre never comes closer than the x500
    half-span (0.38 m) to any chair part that reaches above the block height (the back, 0.925 m; the seat at 0.47 m
    is passable above: gear at 0.75 m), and the search still ends as before (NOT_FOUND, pad)."""
    S3 = {"door_align_crossing": True, "surface_clearance_planning": True, "door_passage_edges": True}
    c = (2.3, 1.45)
    r_off, tr_off = _mock_track(S3, c)
    hb = CFG["uav"]["cruise_alt_m"] - U["low_obstacle_gear_m"] - U["low_obstacle_margin_m"]
    assert min(_dist_to_chair(p, c, hb) for p in tr_off) < 0.38             # the problem is real in the mock
    r_on, tr_on = _mock_track(dict(S3, low_obstacle_layer=True), c)
    d_on = min(_dist_to_chair(p, c, hb) for p in tr_on)
    assert d_on >= 0.38, d_on
    assert r_on["reported"] == "NOT_FOUND" and r_on["landing_err_m"] < 0.3
    # a chair whose back is 0.35 m from door A-B's approach point (2.8, 2.0) honestly blocks that door while room D is
    # not mapped yet: the mission must say SEARCH_INCOMPLETE, never NOT_FOUND
    r_blk, tr_blk = _mock_track(dict(S3, low_obstacle_layer=True), (2.9, 1.45))
    assert r_blk["reported"] == "SEARCH_INCOMPLETE" and min(_dist_to_chair(p, (2.9, 1.45), hb) for p in tr_blk) >= 0.38


def test_wall_faces_and_door_jambs_are_left_to_the_lidar_map():
    """Mock run 1 with the layer: the camera marked the wall faces one 0.1 m cell IN FRONT of the lidar's wall cells;
    at the door jambs that narrowed the 1.0 m doors, the door edges failed and the search ended incomplete. Points in a
    lidar-occupied cell or next to one are not low obstacles."""
    lidar = G.truth_grid(0.1)
    lay = L.LowObstacleLayer(lidar, U)
    boxes = D.wall_boxes()
    for i, (x, y, yaw) in enumerate([(2.6, 2.0, 0.0), (2.7, 1.9, 0.0), (2.8, 2.1, 0.0)]):    # looking at door A-B
        lay.update(float(i), D.render(CAM, (x, y, 1.0), yaw, boxes), CAM, (x, y, 1.0, yaw), lidar_map=lidar)
    assert lay.occupied() == []
    # a real low obstacle in the middle of the room is still marked with the lidar map given
    boxes2 = boxes + D.object_boxes(CHAIR)
    lay2 = L.LowObstacleLayer(lidar, U)
    for i, (x, y, yaw) in enumerate([(1.6, 4.9, 0.0), (1.7, 4.95, 0.0)]):
        lay2.update(float(i), D.render(CAM, (x, y, 1.0), yaw, boxes2), CAM, (x, y, 1.0, yaw), lidar_map=lidar)
    assert _marked_near(lay2, 3.2, 4.9, 0.35)


def test_only_objects_that_can_reach_the_drone_block_planning():
    """Mock run 2 with the layer: a 5 cm small_box 0.2 m from door A-B's exit point blocked the door edge and the search
    ended incomplete. The layer RECORDS everything between the floor and the lidar plane; a cell BLOCKS planning only
    when something there is taller than the drone's lowest point at cruise altitude minus a margin
    (cruise_alt_m - low_obstacle_gear_m - low_obstacle_margin_m)."""
    lidar = G.truth_grid(0.1)
    block_h = CFG["uav"]["cruise_alt_m"] - U["low_obstacle_gear_m"] - U["low_obstacle_margin_m"]
    assert 0.0 < block_h < LOWEST
    for h, blocks in ((0.05, False), (0.12, False), (block_h + 0.05, True), (LOWEST + 0.02, True), (0.925, True)):
        lay = L.LowObstacleLayer(lidar, U)
        boxes = D.wall_boxes() + [(2.7, 2.9, 1.9, 2.1, 0.0, h)]
        for i, (x, y, yaw) in enumerate([(1.0, 2.0, 0.0), (1.1, 2.05, 0.0)]):
            lay.update(float(i), D.render(CAM, (x, y, 1.0), yaw, boxes), CAM, (x, y, 1.0, yaw), lidar_map=lidar)
        assert lay.recorded(), h                                      # always recorded
        assert bool(_marked_near(lay, 2.8, 2.0, 0.2)) is blocks, (h, blocks)
