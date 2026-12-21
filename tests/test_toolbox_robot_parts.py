"""INC-2026-12-21-12: the robot's own parts (gripper finger, hexapod leg) at handle height ~8-9.5 cm from the toolbox
entered gurdy3's handle layer, touched the image border -> false 'partial' + yaw error 2.8-31 deg (Gazebo, saved frames).
Fix: toolbox_yaw.decide drops raised points that cannot be on the object before the estimate (gurdy3 copy unchanged)."""
import glob
import json
import math
import os

import numpy as np
import pytest

from skyfetch_core import REPO_ROOT
from skyfetch_core import grasp_topdown as T
from skyfetch_core import servo as S
from skyfetch_core import toolbox_yaw as TY
from skyfetch_core import wrist_sim as WS

CLS = "mini_toolbox"


def toolbox(x, y, yaw, gz):
    parts = [(-0.06, 0.06, -0.025, 0.025, 0.0, 0.06), (-0.04, -0.03, -0.01, 0.01, 0.06, 0.085),
             (0.03, 0.04, -0.01, 0.01, 0.06, 0.085), (-0.04, 0.04, -0.01, 0.01, 0.085, 0.095)]
    return [{"box": (x + a, x + b, y + c, y + d, gz + e, gz + f), "yaw": yaw, "about": (x, y)} for a, b, c, d, e, f in parts]


def finger_at_corner(Tm, gz, u, v, h=0.10):
    """A 2 cm 'finger' block whose top-centre projects to pixel (u, v), at height h above the floor (like Gazebo)."""
    fx, fy, cx, cy = WS.intrinsics()
    ray = Tm[:3, :3] @ np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
    p0 = Tm[:3, 3]
    s = (gz + h + 0.02 - p0[2]) / ray[2]
    q = p0 + s * ray
    return {"box": (q[0] - 0.012, q[0] + 0.012, q[1] - 0.012, q[1] + 0.012, gz + h - 0.01, gz + h + 0.02)}, q


def scene(off_y, deg, corner):
    a, robot = T.load()
    gz = T.A.ground_z(robot)
    Tm = T.A.T_base_wrist_optical(a, np.array(S.view_q(CLS), float))
    z = np.array(T.zone(CLS))
    xy = (z[0], z[1] + off_y)
    fing, q = finger_at_corner(Tm, gz, *corner)
    sh = toolbox(xy[0], xy[1], math.radians(deg), gz) + [fing]
    dep = WS.render(Tm, sh, gz, noise=0.002, rng=np.random.default_rng(3))
    return dep, Tm, xy, math.hypot(q[0] - xy[0], q[1] - xy[1])


@pytest.mark.parametrize("off_y,corner", [(0.035, (312, 236)), (-0.035, (8, 236))])
def test_finger_at_the_border_no_longer_makes_a_partial_view(off_y, corner):
    dep, Tm, xy, dist = scene(off_y, 30, corner)
    assert 0.07 <= dist <= 0.10, dist                         # where Gazebo had it: 8.0-9.5 cm from the object
    raw = TY.WY.estimate_yaw(dep, WS.intrinsics(), Tm, CLS, xy_hint=xy)
    assert raw.partial                                        # the bug, reproduced on the host
    dec = TY.decide(dep, WS.intrinsics(), Tm, CLS, xy_hint=xy)
    e = dec["yaw_est"]
    assert dec["ok"] and not e["partial"], dec["why"]
    assert math.degrees(TY.circ_err(e["yaw"], math.radians(30), math.pi)) <= 3.0
    assert dec["masked_px"] > 0


def test_a_real_cut_is_still_partial():
    """The toolbox itself at the image edge: the mask keeps object points, so the cut is still seen."""
    a, robot = T.load()
    gz = T.A.ground_z(robot)
    Tm = T.A.T_base_wrist_optical(a, np.array(S.view_q(CLS), float))
    fx, fy, cx, cy = WS.intrinsics()
    ray = Tm[:3, :3] @ np.array([(316 - cx) / fx, (120 - cy) / fy, 1.0])
    s = (gz + 0.09 - Tm[2, 3]) / ray[2]
    q = Tm[:3, 3] + s * ray                                   # handle end at the right border
    xy = (q[0] - 0.02 * math.cos(0.0), q[1])
    yaw = math.atan2(ray[1], ray[0])
    dep = WS.render(Tm, toolbox(q[0], q[1], yaw, gz), gz, noise=0.002, rng=np.random.default_rng(4))
    dec = TY.decide(dep, WS.intrinsics(), Tm, CLS, xy_hint=(q[0], q[1]))
    e = dec["yaw_est"] or {}
    assert e.get("partial") or not dec["ok"]


def test_mask_keeps_every_object_point():
    """No pixel of a lone toolbox (no robot parts) is masked, at the zone and 4 cm off, 12 yaws."""
    a, robot = T.load()
    gz = T.A.ground_z(robot)
    Tm = T.A.T_base_wrist_optical(a, np.array(S.view_q(CLS), float))
    z = np.array(T.zone(CLS))
    for deg in range(0, 180, 15):
        for d in (0.0, 0.04):
            for k in range(8 if d else 1):
                p = z + d * np.array([math.cos(2 * math.pi * k / 8), math.sin(2 * math.pi * k / 8)])
                dep = WS.render(Tm, toolbox(p[0], p[1], math.radians(deg), gz), gz)
                m = TY.robot_part_mask(dep, WS.intrinsics(), Tm, tuple(p))
                assert int(m.sum()) == 0, (deg, d, k)


FRAMES = sorted(glob.glob(str(REPO_ROOT / "results" / "s5a" / "grasp_servo_s5c_mini_toolbox_v1_*" / "mini_toolbox_C*_yaw_*_depth.npy")))


@pytest.mark.skipif(not FRAMES, reason="Gazebo frames not on this machine (results/ is not in git)")
def test_saved_gazebo_frames_read_uncut_and_right():
    n = 0
    for fp in FRAMES:
        d = os.path.dirname(fp)
        k = int(os.path.basename(fp).split("_")[2][1:])
        rec = [json.loads(line) for line in open(os.path.join(d, "tries.jsonl")) if json.loads(line)["try"] == k][0]
        w, xy = rec.get("wrist_yaw") or {}, rec["servo"].get("true_xy")
        if xy is None or w.get("true_base") is None:
            continue
        Tm = np.load(fp.replace("_depth.npy", "_T.npy"))
        dec = TY.decide(np.load(fp), WS.intrinsics(), Tm, CLS, xy_hint=tuple(xy))
        e = dec["yaw_est"]
        assert dec["ok"] and not e["partial"], (fp, dec["why"])
        assert math.degrees(TY.circ_err(e["yaw"], w["true_base"], math.pi)) <= 3.0, fp
        n += 1
    assert n >= 6
