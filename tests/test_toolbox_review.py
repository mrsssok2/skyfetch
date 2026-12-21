"""Toolbox handle yaw with a re-view (user 2026-12-21, decision 1): read the handle at the servo view; if the view is
partial (handle cut by the border) or unsure, move the arm to the REVIEW pose and read again; if still partial or
confidence < 0.5, refuse. A partial view never passes, even at confidence >= 0.5 (Gazebo B3: 14.75 deg at 0.5)."""
import math

import numpy as np
import pytest

from skyfetch_core import grasp_topdown as T
from skyfetch_core import servo as S
from skyfetch_core import toolbox_yaw as TY
from skyfetch_core import wrist_sim as WS

CLS = "mini_toolbox"


def toolbox(x, y, yaw, gz):
    parts = [(-0.06, 0.06, -0.025, 0.025, 0.0, 0.06), (-0.04, -0.03, -0.01, 0.01, 0.06, 0.085),
             (0.03, 0.04, -0.01, 0.01, 0.06, 0.085), (-0.04, 0.04, -0.01, 0.01, 0.085, 0.095)]
    return [{"box": (x + a, x + b, y + c, y + d, gz + e, gz + f), "yaw": yaw, "about": (x, y)} for a, b, c, d, e, f in parts]


def frame(q, xy, yaw, seed=0):
    a, robot = T.load()
    gz = T.A.ground_z(robot)
    Tm = T.A.T_base_wrist_optical(a, np.array(q, float))
    return WS.render(Tm, toolbox(xy[0], xy[1], yaw, gz), gz, noise=0.002, rng=np.random.default_rng(seed)), WS.intrinsics(), Tm


def fake(partial, conf=1.0, yaw=0.3):
    return {"ok": conf >= TY.MIN_CONF, "roll": 0.1 if conf >= TY.MIN_CONF else None, "why": "" if conf >= TY.MIN_CONF else "low",
            "yaw_est": {"yaw": yaw, "confidence": conf, "partial": partial, "method": "handle"}}


def run_with(monkeypatch, results):
    seq = list(results)
    monkeypatch.setattr(TY, "decide", lambda *a, **k: seq.pop(0))
    calls = {"review": 0}

    def review():
        calls["review"] += 1
        return (None, None, None)
    out = TY.decide_with_review(lambda: (None, None, None), review, CLS, (-0.25, 0.0))
    return out, calls["review"]


def test_full_first_view_needs_no_review(monkeypatch):
    out, n = run_with(monkeypatch, [fake(False)])
    assert out["ok"] and n == 0 and out["views"] == 1


def test_partial_first_view_is_re_viewed_and_used_when_full(monkeypatch):
    out, n = run_with(monkeypatch, [fake(True, 0.5), fake(False, 1.0)])
    assert out["ok"] and n == 1 and out["views"] == 2


def test_partial_view_at_confidence_0_5_never_passes(monkeypatch):
    out, n = run_with(monkeypatch, [fake(True, 0.5), fake(True, 0.5)])
    assert not out["ok"] and out["roll"] is None and "partial" in out["why"] and n == 1


def test_low_confidence_after_review_refuses(monkeypatch):
    out, _ = run_with(monkeypatch, [fake(False, 0.3), fake(False, 0.4)])
    assert not out["ok"] and out["roll"] is None


def test_no_aimed_pose_refuses(monkeypatch):
    monkeypatch.setattr(TY, "decide", lambda *a, **k: fake(True, 0.5))
    out = TY.decide_with_review(lambda: (None, None, None), lambda: None, CLS, (0.5, 0.5))
    assert not out["ok"] and out["roll"] is None


def test_no_pose_far_from_the_zone():
    assert TY.review_q(CLS, (0.3, 0.3)) is None


def test_symmetric_class_needs_no_view():
    out = TY.decide_with_review(lambda: pytest.fail("no look needed"), lambda: pytest.fail("no review"), "can", (0.0, 0.0))
    assert out["ok"] and out["roll"] == 0.0


def test_review_pose_within_limits_and_collision_free():
    a, robot = T.load()
    q = np.array(TY.review_q(CLS, T.zone(CLS)))
    for v, n in zip(q, T.A.ARM_JOINTS):
        lo, hi = a.limits[n]
        assert lo + S.LIMIT_MARGIN - 1e-9 <= v <= hi - S.LIMIT_MARGIN + 1e-9
    assert T.A.collision_free(a, q, robot, T.A.ground_z(robot), opening=0.08)


@pytest.mark.parametrize("deg", range(0, 180, 15))
def test_review_pose_reads_the_handle_uncut_wherever_the_servo_leaves_it(deg):
    """Object at the zone, 2 cm and 4 cm (= servo tol_arm) off in 8 directions, measured +-3 mm: aimed re-view pose
    exists, handle uncut, confidence >= 0.5, <= 3 deg."""
    z = np.array(T.zone(CLS))
    y = math.radians(deg)
    rng = np.random.default_rng(deg)
    for d in (0.0, 0.02, 0.04):
        for k in range(8 if d else 1):
            p = z + d * np.array([math.cos(2 * math.pi * k / 8), math.sin(2 * math.pi * k / 8)])
            meas = tuple(p + rng.uniform(-0.003, 0.003, 2))
            q = TY.review_q(CLS, meas)
            assert q is not None, (deg, d, k)
            dep, K, Tm = frame(q, p, y, seed=deg + k)
            dec = TY.decide(dep, K, Tm, CLS, xy_hint=meas)
            e = dec["yaw_est"]
            assert dec["ok"] and not e["partial"], (deg, d, k, dec["why"])
            assert math.degrees(TY.circ_err(e["yaw"], y, math.pi)) <= 3.0, (deg, d, k)


def test_end_to_end_partial_servo_view_then_review():
    """A case the servo view cuts (searched below) is re-viewed and read within 3 deg; roll plan feasible."""
    z = np.array(T.zone(CLS))
    found = None
    for deg in range(0, 180, 15):
        for k in range(8):
            p = z + 0.04 * np.array([math.cos(2 * math.pi * k / 8), math.sin(2 * math.pi * k / 8)])
            dep, K, Tm = frame(S.view_q(CLS), p, math.radians(deg))
            e = TY.decide(dep, K, Tm, CLS, xy_hint=tuple(p))["yaw_est"] or {}
            if e.get("partial"):
                found = (deg, p)
                break
        if found:
            break
    assert found, "expected at least one partial servo view at 4 cm"
    deg, p = found
    out = TY.decide_with_review(lambda: frame(S.view_q(CLS), p, math.radians(deg)),
                                lambda: frame(TY.review_q(CLS, tuple(p)), p, math.radians(deg)), CLS, tuple(p))
    assert out["ok"] and out["views"] == 2
    assert math.degrees(TY.circ_err(out["yaw_est"]["yaw"], math.radians(deg), math.pi)) <= 3.0
    assert T.plan(CLS, tuple(p), roll=out["roll"])["ok"]
