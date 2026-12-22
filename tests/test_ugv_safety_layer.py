"""Hexapod safety layer (user 2026-12-22, after d5: the hexapod planned through unknown cells and walked into the
unmapped C-D wall). Tests first.
  * flag ugv_unknown_blocked: unknown map cells are blocked for the hexapod, with the same clearance as walls;
  * flag ugv_lidar_stop_guard: the walk stops if the hexapod's OWN lidar sees an obstacle ahead within
    footprint + margin, whatever the map says (thresholds in config/safety.yaml ugv_lidar_guard)."""
import math

import pytest
import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core import fetch_chain as FC
from skyfetch_core import grid as G
from skyfetch_core import lidar_guard as LG
from skyfetch_core.carry_walker import CarryWalker
from skyfetch_core.config import load_yaml, safety

FLAGS = yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))
CFG = load_yaml("mission.yaml")
GC = safety()["ugv_lidar_guard"]


def test_flags_default_off():
    for f in ("ugv_unknown_blocked", "ugv_lidar_stop_guard", "explore_until_hexapod_path"):
        assert FLAGS[f] is False


def test_guard_thresholds_pinned():
    assert GC["footprint_r_m"] >= 0.34
    assert GC["stop_margin_m"] >= 0.10
    assert GC["self_ignore_m"] <= 0.30
    assert GC["min_points"] <= 2
    assert GC["scan_max_age_s"] <= 0.3


# ---- lidar guard (pure geometry) -----------------------------------------------------------------------------------
def wall_scan(x, y, yaw, wall_x=None, wall_y=None, n=360, extra=()):
    """Body-frame beam angles + ranges of an infinite wall x = wall_x (or y = wall_y) seen from (x, y, yaw)."""
    ang = [-math.pi + 2 * math.pi * i / n for i in range(n)]
    r = []
    for a in ang:
        aw = a + yaw
        best = math.inf
        if wall_x is not None and abs(math.cos(aw)) > 1e-9:
            t = (wall_x - x) / math.cos(aw)
            if t > 0:
                best = min(best, t)
        if wall_y is not None and abs(math.sin(aw)) > 1e-9:
            t = (wall_y - y) / math.sin(aw)
            if t > 0:
                best = min(best, t)
        r.append(best if 0.15 <= best <= 8.0 else math.inf)
    for a_body, rr in extra:
        i = min(range(n), key=lambda k: abs(ang[k] - a_body))
        r[i] = rr
    return ang, r


@pytest.mark.parametrize("yaw", [0.0, math.pi / 2, math.pi, -2.0])
def test_wall_ahead_inside_the_margin_stops(yaw):
    d = GC["footprint_r_m"] + GC["stop_margin_m"] - 0.02
    ang, r = wall_scan(0.0, 0.0, yaw, wall_x=d)
    res = LG.check(0.0, 0.0, yaw, (1.0, 0.0), ang, r, GC)
    assert res["stop"] and res["nearest_ahead_m"] <= d + 0.01


def test_wall_ahead_beyond_the_margin_does_not_stop():
    ang, r = wall_scan(0.0, 0.0, 0.0, wall_x=GC["footprint_r_m"] + GC["stop_margin_m"] + 0.05)
    assert not LG.check(0.0, 0.0, 0.0, (1.0, 0.0), ang, r, GC)["stop"]


def test_wall_behind_or_beside_does_not_stop():
    ang, r = wall_scan(0.0, 0.0, 0.0, wall_x=-0.40)                  # behind the direction of travel
    assert not LG.check(0.0, 0.0, 0.0, (1.0, 0.0), ang, r, GC)["stop"]
    ang, r = wall_scan(0.0, 0.0, 0.0, wall_y=0.50)                   # door jamb / wall 0.5 m to the side, walking along it
    assert not LG.check(0.0, 0.0, 0.0, (1.0, 0.0), ang, r, GC)["stop"]


def test_sideways_walk_uses_the_travel_direction_not_the_heading():
    ang, r = wall_scan(0.0, 0.0, 0.0, wall_y=0.40)                   # wall to the left; heading +x, walking +y
    assert LG.check(0.0, 0.0, 0.0, (0.0, 1.0), ang, r, GC)["stop"]
    assert not LG.check(0.0, 0.0, 0.0, (1.0, 0.0), ang, r, GC)["stop"]


def test_carried_object_and_arm_inside_self_ignore_are_ignored():
    ang, r = wall_scan(0.0, 0.0, 0.0, extra=[(math.pi, 0.25), (math.pi + 0.05, 0.26), (math.pi - 0.05, 0.27)])
    assert not LG.check(0.0, 0.0, 0.0, (-1.0, 0.0), ang, r, GC)["stop"]


def test_single_noise_return_does_not_stop_two_do():
    ang, r = wall_scan(0.0, 0.0, 0.0, extra=[(0.0, 0.40)])
    assert not LG.check(0.0, 0.0, 0.0, (1.0, 0.0), ang, r, GC)["stop"]
    ang, r = wall_scan(0.0, 0.0, 0.0, extra=[(0.0, 0.40), (0.02, 0.40)])
    assert LG.check(0.0, 0.0, 0.0, (1.0, 0.0), ang, r, GC)["stop"]


def test_no_motion_never_stops():
    ang, r = wall_scan(0.0, 0.0, 0.0, wall_x=0.36)
    assert not LG.check(0.0, 0.0, 0.0, (0.0, 0.0), ang, r, GC)["stop"]


# ---- the walker ---------------------------------------------------------------------------------------------------
def test_walker_stops_on_the_guard_and_walks_blind_never():
    w = CarryWalker([(0.0, 0.0), (2.0, 0.0)], 0.08, 0.0, guard=GC)
    w.on_pose(0.0, 0.0, 0.0, 0.0)
    assert w.tick(0.05) == (0.0, 0.0, 0.0)                           # guard on, no scan yet: no motion
    ang, r = wall_scan(0.0, 0.0, 0.0, wall_x=5.0)
    w.on_scan(0.05, ang, r)
    vx, vy, _ = w.tick(0.1)
    assert vx > 0
    ang, r = wall_scan(0.0, 0.0, 0.0, wall_x=0.40)
    w.on_scan(0.15, ang, r)
    assert w.tick(0.2) == (0.0, 0.0, 0.0) and w.aborted and w.abort_why.startswith("lidar")
    assert w.done


def test_walker_stale_scan_gives_zero_command():
    w = CarryWalker([(0.0, 0.0), (2.0, 0.0)], 0.08, 0.0, guard=GC)
    w.on_pose(1.0, 0.0, 0.0, 0.0)
    ang, r = wall_scan(0.0, 0.0, 0.0, wall_x=5.0)
    w.on_scan(0.0, ang, r)
    assert w.tick(1.0) == (0.0, 0.0, 0.0) and not w.aborted


def test_walker_without_guard_unchanged():
    w = CarryWalker([(0.0, 0.0), (2.0, 0.0)], 0.08, 0.0)
    w.on_pose(0.0, 0.0, 0.0, 0.0)
    assert w.tick(0.05)[0] > 0


# ---- unknown cells -------------------------------------------------------------------------------------------------
def two_rooms(gap_unknown: bool):
    """Rooms x 0-4 / 4-8 (y 0-3) split by a wall at x = 4 with a door at y 2.0-3.0 ... and the wall part y 0-1.6
    UNKNOWN (never mapped) when gap_unknown."""
    g = G.Grid(84, 34, 0.1, origin=(-0.2, -0.2), fill=G.FREE)
    for iy in range(g.h):
        for ix in range(g.w):
            x, y = g.to_world(ix, iy)
            if abs(x - 4.0) < 0.06 or x < 0.0 or x > 8.0 or y < 0.0 or y > 3.0:
                g.set(ix, iy, G.OCC)
    for iy in range(g.h):
        for ix in range(g.w):
            x, y = g.to_world(ix, iy)
            if abs(x - 4.0) < 0.06 and 1.9 <= y <= 2.9:
                g.set(ix, iy, G.FREE)                                  # the door
            if gap_unknown and 3.5 <= x <= 4.5 and 0.0 <= y <= 1.6:
                g.set(ix, iy, G.UNKNOWN)                               # unmapped wall stretch
    return g


H = {"drone": {"xy": [1.0, 1.0]}, "low_cells": []}


def through_unknown(g, pts):
    n = 0
    for a, b in zip(pts, pts[1:]):
        m = max(1, int(math.dist(a[:2], b[:2]) / 0.02))
        for i in range(m + 1):
            x = a[0] + (b[0] - a[0]) * i / m
            y = a[1] + (b[1] - a[1]) * i / m
            if g.cells[g.to_cell(x, y)[1] * g.w + g.to_cell(x, y)[0]] == G.UNKNOWN:
                n += 1
    return n


def test_off_routes_through_unknown_on_avoids_it():
    g = two_rooms(True)
    off = FC.blocked_for_hexapod(g, H, CFG)
    on = FC.blocked_for_hexapod(g, H, CFG, unknown_blocked=True)
    p_off = FC._route(g, off, (2.0, 0.8), (6.0, 0.8))
    p_on = FC._route(g, on, (2.0, 0.8), (6.0, 0.8))
    assert through_unknown(g, p_off) > 0                             # the d5 failure, reproduced
    assert p_on is not None and through_unknown(g, p_on) == 0
    assert any(1.9 <= p[1] <= 2.9 for p in p_on if abs(p[0] - 4.0) < 0.6)   # through the door


def test_unknown_gets_the_wall_clearance():
    g = two_rooms(True)
    on = FC.blocked_for_hexapod(g, H, CFG, unknown_blocked=True)
    c = CFG["ugv"]["clearance_m"]
    unk = [g.to_world(k % g.w, k // g.w) for k in range(len(g.cells)) if g.cells[k] == G.UNKNOWN]
    for k in range(len(g.cells)):
        if not on[k]:
            x, y = g.to_world(k % g.w, k // g.w)
            assert min(math.hypot(x - ux, y - uy) for ux, uy in unk) > c - 1e-9


# ---- whole chain, MOCK (d5 reproduced: the mock drone's map leaves the C-D wall south of the door unknown) ---------
from skyfetch_core import world_spec as W  # noqa: E402
from skyfetch_mock.chain import run_chain  # noqa: E402

DEV2 = {s["id"]: s for s in yaml.safe_load(open(REPO_ROOT / "tests" / "dev" / "s5c_dev_v2.yaml"))["scenarios"]}
BASE = {"carry_mode": "walk", "ugv_door_crossing": True, "ugv_wrist_yaw": True, "held_check_per_class": True}


def min_route_wall_dist(c):
    d = math.inf
    for k in ("out", "carry"):
        pts = [p[:2] for p in (c["routes"].get(k) or {}).get("pts", [])]
        for a, b in zip(pts, pts[1:]):
            m = max(1, int(math.dist(a, b) / 0.02))
            for i in range(m + 1):
                d = min(d, W.dist_to_walls(a[0] + (b[0] - a[0]) * i / m, a[1] + (b[1] - a[1]) * i / m))
    return d


def test_d5_old_route_crosses_a_wall_in_the_mock():
    r = run_chain(DEV2["d5_mini_cone"], overrides=BASE)
    assert min_route_wall_dist(r["chain"]) < 0.05            # the d5 failure, reproduced


def test_d5_unknown_blocked_route_keeps_off_the_walls():
    r = run_chain(DEV2["d5_mini_cone"], overrides=dict(BASE, ugv_unknown_blocked=True))
    assert r["pass"], r.get("reasons")
    assert min_route_wall_dist(r["chain"]) >= CFG["ugv"]["clearance_m"] - 0.1


def test_d5_guard_alone_stops_before_the_wall():
    r = run_chain(DEV2["d5_mini_cone"], overrides=dict(BASE, ugv_lidar_stop_guard=True))
    c = r["chain"]
    assert c["result"] == "FAILED_LIDAR_STOP" and r["reported"] != "FETCHED" and not r.get("false_claim")
    assert c["lidar_stop"]["nearest_ahead_m"] > GC["footprint_r_m"]          # stopped before the footprint touched it


@pytest.mark.parametrize("sid", ["d5_mini_cone", "d6_mini_toolbox"])
def test_both_on_no_false_guard_stop(sid):
    r = run_chain(DEV2[sid], overrides=dict(BASE, ugv_unknown_blocked=True, ugv_lidar_stop_guard=True))
    assert r["pass"], (r["reported"], r.get("reasons"))
    assert "lidar_stop" not in r["chain"]


DEV1 = yaml.safe_load(open(REPO_ROOT / "tests" / "dev" / "s5c_dev_v1.yaml"))["scenarios"]


@pytest.mark.parametrize("sc", DEV1, ids=[s["id"] for s in DEV1])
def test_dev_v1_unchanged_with_both_on(sc):
    r = run_chain(sc, overrides=dict(BASE, ugv_unknown_blocked=True, ugv_lidar_stop_guard=True))
    assert r["pass"] and "lidar_stop" not in r["chain"]
