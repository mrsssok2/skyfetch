"""Hexapod live-scan door centre (flag ugv_door_crossing; user 2026-12-21): at the approach point the hexapod measures
the door edges in its OWN 2D lidar scan (skyfetch_core.door_scan.measure_door, as the drone) and crosses on that
centreline instead of the drone map's. Unclear edges = not aligned: re-measure once, then the walk stops (never
crosses unaligned). Tests first. Hexapod lidar (gurdy robot.yaml): 360 rays, full circle, 0.15-8 m, noise 0.01 m."""
import math
import random

import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core import door_scan as DS
from skyfetch_core import ugv_doors as UD
from skyfetch_core import world_spec as W
from skyfetch_core.walk_follow import Follower

U = yaml.safe_load(open(REPO_ROOT / "config" / "mission.yaml"))["ugv"]
ANG = DS.lidar_angles(360, -3.1415925, 3.1415925)
CX, CY = W.door_centre("A-B")            # wall x = 4.0, opening y 1.5 .. 2.5, normal +x / -x


def _scan(x, y, yaw=0.0, noise=0.01, seed=0, extra=()):
    rng = random.Random(seed)
    world = [a + yaw for a in ANG]
    r = DS.scan_rects(list(W.wall_rects()) + list(extra), x, y, world, rmin=0.15, rmax=8.0)
    return world, [v + rng.gauss(0, noise) if math.isfinite(v) else v for v in r]


def test_measures_the_true_centre_from_the_approach_point_with_a_wrong_map_guess():
    errs = []
    for seed in range(10):
        for guess_dy in (-0.07, 0.0, 0.07):
            ax, ay = CX - U["door_approach_m"], CY + 0.03
            ang, rng = _scan(ax, ay, yaw=2.6, seed=seed)
            d, why = UD.measure(ax, ay, ang, rng, (CX, CY + guess_dy), (1.0, 0.0), U)
            assert d is not None, why
            errs.append(abs(d.centre[1] - CY))
    assert max(errs) <= 0.02


def test_the_held_object_behind_the_body_does_not_spoil_the_measurement():
    ax, ay = CX - U["door_approach_m"], CY
    can = [(ax + 0.22, ax + 0.29, ay - 0.035, ay + 0.035)]     # carried behind (door ahead in +x? no: away from it)
    ang, rng = _scan(ax, ay, yaw=math.pi, extra=can)
    d, why = UD.measure(ax, ay, ang, rng, (CX, CY + 0.05), (1.0, 0.0), U)
    assert d is not None and abs(d.centre[1] - CY) <= 0.02, why


def test_unclear_edges_are_not_a_measurement():
    ax, ay = CX - U["door_approach_m"], CY
    ang, rng = _scan(ax, ay)
    rng = [math.inf] * len(rng)                                 # nothing seen
    d, why = UD.measure(ax, ay, ang, rng, (CX, CY), (1.0, 0.0), U)
    assert d is None and why


def _route():
    a = (CX - U["door_approach_m"], CY + 0.06)                 # the map put the door 6 cm off
    c = (CX, CY + 0.06)
    e = (CX + U["door_approach_m"], CY + 0.06)
    return [(CX - 1.5, 2.6), (a[0], a[1], "approach"), (c[0], c[1], "door"), (e[0], e[1], "exit"), (5.5, 2.3)]


def _door_cfg(measure):
    return dict(arrive_tol=U["door_arrive_tol_m"], align_tol=U["door_align_tol_m"], settle_s=U["door_settle_s"],
                max_s=U["door_align_max_s"], measure=measure, approach_m=U["door_approach_m"])


def _walk(f, x, y, dt=0.05, n=40000):
    t, path = 0.0, [(x, y)]
    for _ in range(n):
        vx, vy, _ = f.cmd(x, y, 0.0, t)
        if f.done:
            break
        x, y, t = x + vx * dt, y + vy * dt, t + dt
        path.append((x, y))
    return path


def test_crosses_on_the_measured_centreline_not_the_maps():
    def meas(x, y, yaw, guess, normal):
        ang, rng = _scan(x, y, seed=int(t_[0]))
        t_[0] += 1
        return UD.measure(x, y, ang, rng, guess, normal, U)
    t_ = [0]
    f = Follower(_route(), speed=0.08, yaw_hold=0.0, speed_max=0.08, k_ct=U["cross_track_k"], door=_door_cfg(meas))
    path = _walk(f, CX - 1.5, 2.6)
    assert f.done and not f.aborted, f.abort_why
    inside = [p for p in path if abs(p[0] - CX) <= 0.25]
    assert inside and max(abs(p[1] - CY) for p in inside) <= U["door_align_tol_m"] + 0.02
    rec = f.doors[0]
    assert rec["source"] == "scan" and abs(rec["measured_centre"][1] - CY) <= 0.02
    assert rec["map_centre"] == [round(CX, 3), round(CY + 0.06, 3)]


def test_a_failed_measurement_is_retried_once_then_the_walk_stops_before_the_door():
    calls = []

    def meas(x, y, yaw, guess, normal):
        calls.append(1)
        return None, "left edge not clear"
    f = Follower(_route(), speed=0.08, yaw_hold=0.0, speed_max=0.08, k_ct=U["cross_track_k"], door=_door_cfg(meas))
    path = _walk(f, CX - 1.5, 2.6)
    assert f.aborted and "not measured" in f.abort_why and len(calls) == 2
    assert max(x for x, _ in path) < CX - 0.3


def test_scan_vs_truth_per_crossing():
    from skyfetch_core.s5c_report import scan_vs_truth
    out = scan_vs_truth([{"measured_centre": [CX + 0.004, CY - 0.012], "map_centre": [CX, CY + 0.06],
                          "source": "scan", "aligned": True}])
    assert out[0]["door"] == "A-B" and abs(out[0]["scan_lateral_err_m"] - 0.012) < 1e-6
    assert abs(out[0]["map_lateral_err_m"] - 0.06) < 1e-6


def _dev(sid):
    return {s["id"]: s for s in yaml.safe_load(open(REPO_ROOT / "tests/dev/s5c_dev_v1.yaml"))["scenarios"]}[sid]


def test_mock_d2_measures_both_crossings_in_the_live_scan():
    from skyfetch_core.s5c_report import scan_vs_truth
    from skyfetch_mock.chain import run_chain
    r = run_chain(_dev("d2_extinguisher"), overrides={"carry_mode": "walk", "ugv_door_crossing": True})
    assert r["reported"] == "FETCHED", r["chain"].get("why")
    sv = scan_vs_truth(r["chain"]["door_scans"] + r["chain"]["walk"]["doors"])
    assert [s["door"] for s in sv] == ["A-B", "A-B"]
    assert all(s["source"] == "scan" and s["aligned"] and s["scan_lateral_err_m"] <= 0.02 for s in sv)


def test_mock_blind_lidar_stops_the_teleport_walk_before_the_door():
    from skyfetch_mock.chain import run_chain
    r = run_chain(_dev("d2_extinguisher"), overrides={"carry_mode": "walk", "ugv_door_crossing": True},
                  port_kw={"blind_lidar": True})
    assert r["reported"] == "FAILED_DOOR_NOT_MEASURED" and r["pass"] is False
    assert r["chain"]["door_scans"][0]["measure_fails"] == 2
