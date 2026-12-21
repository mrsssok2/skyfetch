"""Hexapod door crossing (flag ugv_door_crossing; user 2026-12-21 after the d2 near-miss: the walking footprint came
6 mm from the A-B jamb, 16 cm off the door centre). Tests first:
  * the walk controller steers back onto the route line (cross-track), never above the carry speed;
  * routes through a door go approach -> centre -> exit on the door's centreline (door clearances unchanged);
  * at the approach point the robot stops, settles, checks its offset from the centreline and crosses only aligned;
    not aligned within the time limit -> the walk stops (never crosses unaligned);
  * the report gives the min footprint-to-door-frame gap per crossing."""
import math

from skyfetch_core import fetch_chain as FC
from skyfetch_core import grid as G
from skyfetch_core import ugv_doors as UD
from skyfetch_core import world_spec as W
from skyfetch_core.walk_follow import Follower



def _cfg():
    import yaml
    from skyfetch_core import REPO_ROOT
    return yaml.safe_load(open(REPO_ROOT / "config" / "mission.yaml"))


def _walk(f, x, y, yaw=0.0, dt=0.05, n=20000, drift=(0.0, 0.0), on_stop=None):
    """Kinematic robot: commanded base velocity, plus a constant world-frame drift (the gait's sideways creep)."""
    t, path, vmax = 0.0, [(x, y)], 0.0
    for _ in range(n):
        vx, vy, wz = f.cmd(x, y, yaw, t)
        vmax = max(vmax, math.hypot(vx, vy))
        if f.done:
            break
        c, s = math.cos(yaw), math.sin(yaw)
        moving = abs(vx) + abs(vy) > 0
        x += ((c * vx - s * vy) + (drift[0] if moving else 0.0)) * dt
        y += ((s * vx + c * vy) + (drift[1] if moving else 0.0)) * dt
        if not moving and on_stop is not None:
            x, y = on_stop(t, x, y)
        yaw += wz * dt
        t += dt
        path.append((x, y))
    return path, vmax, t


def _lateral(p, a, b):
    ux, uy = b[0] - a[0], b[1] - a[1]
    L = math.hypot(ux, uy)
    return abs((p[0] - a[0]) * uy - (p[1] - a[1]) * ux) / L


def test_cross_track_steers_back_onto_the_line():
    f = Follower([(0, 0), (2, 0)], speed=0.08, yaw_hold=0.0, speed_max=0.08, k_ct=8.0)
    path, vmax, _ = _walk(f, 0.0, 0.15)
    assert f.done and vmax <= 0.08 + 1e-9
    assert max(abs(y) for x, y in path if x > 0.6) < 0.02


def test_cross_track_holds_the_line_against_sideways_creep():
    on = Follower([(0, 0), (2, 0)], speed=0.08, yaw_hold=0.0, speed_max=0.08, k_ct=8.0)
    off = Follower([(0, 0), (2, 0), (2.0, 0.0)], speed=0.08, yaw_hold=0.0, speed_max=0.08)
    p_on, _, _ = _walk(on, 0.0, 0.0, drift=(0.0, 0.01))
    p_off, _, _ = _walk(off, 0.0, 0.0, drift=(0.0, 0.01))
    assert max(abs(y) for _, y in p_on) < 0.02
    assert max(abs(y) for _, y in p_off) > max(abs(y) for _, y in p_on)


def _door_route():
    g = G.truth_grid(0.1)
    c = _cfg()
    h = {"drone": {"xy": [1.0, 1.0]}, "low_cells": []}
    blocked = FC.blocked_for_hexapod(g, h, c)
    pts = FC._route(g, blocked, (1.0, 3.0), (5.8, 2.8))
    return g, blocked, c, UD.door_route(g, blocked, pts, c["ugv"])


def test_route_through_a_door_goes_approach_centre_exit_on_the_centreline():
    g, blocked, c, (wp, doors) = _door_route()
    assert len(doors) == 1
    tags = [p[2] if len(p) > 2 else None for p in wp]
    i = tags.index("approach")
    assert tags[i + 1:i + 3] == ["door", "exit"]
    a, d, e = wp[i], wp[i + 1], wp[i + 2]
    cx, cy = W.door_centre("A-B")
    assert math.dist(d[:2], (cx, cy)) < 0.06                    # the map's door centre (0.1 m truth grid)
    assert abs(a[1] - d[1]) < 1e-6 and abs(e[1] - d[1]) < 1e-6 # straight across (door normal = x)
    assert a[0] < cx < e[0]
    assert math.dist(a[:2], d[:2]) >= c["ugv"]["door_approach_min_m"] - 1e-9
    assert G.blocked_mask is not None and c["ugv"]["clearance_m"] == 0.35   # clearances unchanged


def test_a_route_without_doors_is_unchanged():
    g = G.truth_grid(0.1)
    c = _cfg()
    blocked = FC.blocked_for_hexapod(g, {"drone": {"xy": [1.0, 1.0]}, "low_cells": []}, c)
    pts = FC._route(g, blocked, (1.0, 3.0), (2.5, 2.5))
    wp, doors = UD.door_route(g, blocked, pts, c["ugv"])
    assert doors == [] and [tuple(p[:2]) for p in wp] == [tuple(p) for p in pts]


def _follower(wp, u):
    return Follower(wp, speed=0.08, yaw_hold=0.0, speed_max=0.08, k_ct=u["cross_track_k"],
                    door=dict(arrive_tol=u["door_arrive_tol_m"], align_tol=u["door_align_tol_m"],
                              settle_s=u["door_settle_s"], max_s=u["door_align_max_s"]))


def test_stops_at_the_approach_point_then_crosses_aligned():
    g, blocked, c, (wp, doors) = _door_route()
    f = _follower(wp, c["ugv"])
    stops = []
    path, vmax, _ = _walk(f, 1.0, 3.0, drift=(0.0, 0.004), on_stop=lambda t, x, y: (stops.append(t), (x, y))[1])
    assert f.done and not f.aborted and vmax <= 0.08 + 1e-9
    assert len(stops) >= int(c["ugv"]["door_settle_s"] / 0.05) - 1         # stood still at the approach point
    i = [p[2] if len(p) > 2 else None for p in wp].index("approach")
    a, e = wp[i][:2], wp[i + 2][:2]
    inside = [p for p in path if abs(p[0] - 4.0) <= 0.25]                   # within the wall band
    assert inside and max(_lateral(p, a, e) for p in inside) <= c["ugv"]["door_align_tol_m"]
    assert f.doors[0]["aligned"] and f.doors[0]["offset_m"] <= c["ugv"]["door_align_tol_m"]


def test_never_crosses_unaligned():
    g, blocked, c, (wp, doors) = _door_route()
    f = _follower(wp, c["ugv"])
    kick = lambda t, x, y: (x, y + 0.002)                                   # settles sideways every time it stops
    path, _, _ = _walk(f, 1.0, 3.0, on_stop=kick)
    assert f.aborted and "not aligned" in f.abort_why
    assert max(x for x, _ in path) < 4.0 - 0.3                              # never entered the door


def test_crossing_gaps_per_door():
    from skyfetch_core.s5c_report import door_crossings
    cx, cy = W.door_centre("A-B")
    samples = [(cx - 0.8 + 0.02 * k, cy + 0.05) for k in range(81)]
    out = door_crossings(samples)
    assert len(out) == 1 and out[0]["door"] == "A-B"
    assert abs(out[0]["min_gap_m"] - (0.5 - 0.05 - 0.34)) < 1e-3 and abs(out[0]["max_off_centre_m"] - 0.05) < 1e-6


def test_flag_default_off():
    import yaml
    from skyfetch_core import REPO_ROOT
    assert yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))["ugv_door_crossing"] is False


def _dev(sid):
    import yaml
    from skyfetch_core import REPO_ROOT
    return {s["id"]: s for s in yaml.safe_load(open(REPO_ROOT / "tests/dev/s5c_dev_v1.yaml"))["scenarios"]}[sid]


def test_mock_d2_with_the_flag_crosses_door_a_b_aligned_both_ways_and_fetches():
    from skyfetch_mock.chain import run_chain
    r = run_chain(_dev("d2_extinguisher"), overrides={"carry_mode": "walk", "ugv_door_crossing": True})
    assert r["reported"] == "FETCHED", r["chain"].get("why")
    rt = r["chain"]["routes"]
    for leg in ("out", "carry"):
        tags = [p[2] for p in rt[leg]["pts"] if len(p) > 2]
        assert tags.count("approach") == 1 and tags.count("exit") == 1, (leg, rt[leg]["pts"])
    w = r["chain"]["walk"]
    assert len(w["doors"]) == 1 and w["doors"][0]["aligned"]


def test_mock_d2_without_the_flag_keeps_the_plain_route():
    from skyfetch_mock.chain import run_chain
    r = run_chain(_dev("d2_extinguisher"), overrides={"carry_mode": "walk"})
    assert all(len(p) == 2 for p in r["chain"]["routes"]["carry"]["pts"])


def test_an_unaligned_door_stops_the_chain_before_the_door():
    from skyfetch_mock.chain import run_chain
    r = run_chain(_dev("d2_extinguisher"), overrides={"carry_mode": "walk", "ugv_door_crossing": True},
                  port_kw={"door_kick_m": 0.06})
    assert r["reported"] == "FAILED_DOOR_NOT_ALIGNED" and r["pass"] is False
