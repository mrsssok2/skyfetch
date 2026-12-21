"""mini_toolbox top grasp with the handle axis from the wrist camera (user 2026-12-21, decision 2; flag ugv_wrist_yaw,
default off). gurdy3 wrist_yaw.py is an unchanged copy (third_party, provenance); the finger closing axis is turned
ACROSS the handle bar with the wrist roll (gurdy3 grasp_test.best_roll, copied). Synthetic wrist frames (wrist_sim,
2 mm noise) of the Gazebo collision model (body + 2 posts + bar), rotated in yaw. MOCK, not physics."""
import hashlib
import math
import subprocess

import numpy as np
import pytest
import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core import grasp_topdown as T
from skyfetch_core import servo as S
from skyfetch_core import toolbox_yaw as TY
from skyfetch_core import wrist_sim as WS

CLS = "mini_toolbox"


def toolbox(x, y, yaw, gz):
    """Gazebo collision boxes of small_mini_toolbox_* (model frame), turned by yaw about (x, y)."""
    parts = [(-0.06, 0.06, -0.025, 0.025, 0.0, 0.06), (-0.04, -0.03, -0.01, 0.01, 0.06, 0.085),
             (0.03, 0.04, -0.01, 0.01, 0.06, 0.085), (-0.04, 0.04, -0.01, 0.01, 0.085, 0.095)]
    return [{"box": (x + a, x + b, y + c, y + d, gz + e, gz + f), "yaw": yaw, "about": (x, y)} for a, b, c, d, e, f in parts]


def frame(xy, yaw, seed=0):
    a, robot = T.load()
    gz = T.A.ground_z(robot)
    Tm = T.A.T_base_wrist_optical(a, np.array(S.view_q(CLS)))
    return WS.render(Tm, toolbox(xy[0], xy[1], yaw, gz), gz, noise=0.002, rng=np.random.default_rng(seed)), WS.intrinsics(), Tm


def test_flag_default_off_and_the_copy_is_unchanged():
    assert yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))["ugv_wrist_yaw"] is False
    mine = (REPO_ROOT / "third_party/gurdy_core/gurdy_core/wrist_yaw.py").read_bytes()
    try:
        ref = subprocess.run(["git", "-C", str(REPO_ROOT.parent / "gurdy3"), "show", "HEAD:gurdy_core/gurdy_core/wrist_yaw.py"],
                             capture_output=True, check=True).stdout
    except (subprocess.CalledProcessError, FileNotFoundError):
        pytest.skip("gurdy3 not available")
    assert hashlib.sha256(mine).hexdigest() == hashlib.sha256(ref).hexdigest()


def test_grasp_height_puts_the_tips_above_the_body_and_the_pads_on_the_bar():
    h = T.grasp_h(CLS)
    assert h == pytest.approx(0.09)                 # gurdy3 PICKABLE grasp_h: bar 0.085-0.095
    assert h - 0.02 >= 0.06 + 0.005                 # finger tips (2 cm below the centre) >= 5 mm above the body top


def test_rotated_box_render_matches_the_axis_swapped_box():
    a, robot = T.load()
    gz = T.A.ground_z(robot)
    Tm = T.A.T_base_wrist_optical(a, np.array(S.view_q(CLS)))
    x, y = T.zone(CLS)
    r = WS.render(Tm, [{"box": (x - 0.06, x + 0.06, y - 0.025, y + 0.025, gz, gz + 0.06), "yaw": math.pi / 2, "about": (x, y)}], gz)
    s = WS.render(Tm, [{"box": (x - 0.025, x + 0.025, y - 0.06, y + 0.06, gz, gz + 0.06)}], gz)
    fin = np.isfinite(r) & np.isfinite(s)
    assert (np.isfinite(r) == np.isfinite(s)).mean() > 0.999 and np.abs(r[fin] - s[fin]).max() < 1e-4


@pytest.mark.parametrize("deg", range(0, 180, 15))
@pytest.mark.parametrize("d", [0.0, 0.02])
def test_handle_yaw_from_the_wrist_view_at_the_zone(deg, d):
    """After the servo the object is within ~2 cm of the zone: the handle axis is read within 3 deg."""
    z = np.array(T.zone(CLS))
    for k in range(4 if d else 1):
        ang = math.pi / 4 + k * math.pi / 2
        xy = z + d * np.array([math.cos(ang), math.sin(ang)])
        dep, K, Tm = frame(xy, math.radians(deg), seed=deg + k)
        dec = TY.decide(dep, K, Tm, CLS, xy_hint=tuple(xy))
        assert dec["ok"], (deg, d, k, dec)
        assert dec["yaw_est"]["method"] == "handle" and dec["yaw_est"]["confidence"] >= TY.MIN_CONF
        err = math.degrees(TY.circ_err(dec["yaw_est"]["yaw"], math.radians(deg), math.pi))
        assert err <= 3.0, (deg, d, k, err)


@pytest.mark.parametrize("deg", range(0, 180, 10))
def test_roll_turns_the_finger_axis_across_the_handle_and_the_plan_is_feasible(deg):
    yaw = math.radians(deg)
    z = T.zone(CLS)
    roll = TY.best_roll(CLS, z, yaw)
    a, _ = T.load()
    lo, hi = a.limits["arm_wrist_roll"]
    assert lo <= roll <= hi
    p = T.plan(CLS, z, roll=roll)
    assert p["ok"], (deg, roll, p["reason"])
    f = TY.finger_axis_xy(a, np.array(p["waypoints"][p["i_grasp"]]))
    across = np.array([-math.sin(yaw), math.cos(yaw)])                   # the handle's short (y) axis
    assert abs(float(f @ across)) >= math.cos(math.radians(3.0)), deg   # closing axis within 3 deg of across the bar


def test_low_confidence_or_no_view_refuses_never_guesses():
    dep = np.full((240, 320), np.inf, np.float32)
    a, robot = T.load()
    Tm = T.A.T_base_wrist_optical(a, np.array(S.view_q(CLS)))
    dec = TY.decide(dep, WS.intrinsics(), Tm, CLS, xy_hint=T.zone(CLS))
    assert not dec["ok"] and dec["roll"] is None and dec["why"]


def test_symmetric_classes_keep_roll_zero():
    dec = TY.decide(None, None, None, "can")
    assert dec["ok"] and dec["roll"] == 0.0


def test_view_pose_within_limits_with_margin_and_collision_free():
    a, robot = T.load()
    q = np.array(S.view_q(CLS))
    for v, n in zip(q, T.A.ARM_JOINTS):
        lo, hi = a.limits[n]
        assert lo + S.LIMIT_MARGIN - 1e-9 <= v <= hi - S.LIMIT_MARGIN + 1e-9
    assert T.A.collision_free(a, q, robot, T.A.ground_z(robot), opening=0.08)


class ToolboxRig:
    """test_servo.FakeRig for the toolbox (base at the origin, yaw 0; step moves the base exactly)."""

    def __init__(self, xy, yaw, seed=0):
        a, robot = T.load()
        self.a, self.gz = a, T.A.ground_z(robot)
        self.obj, self.yaw, self.base, self.t = np.array(xy, float), yaw, np.zeros(2), 0.0
        self.q = np.array(S.view_q(CLS))
        self.rng = np.random.default_rng(seed)

    def now(self):
        return self.t

    def wrist_view(self):
        self.t += 0.5
        Tm = T.A.T_base_wrist_optical(self.a, self.q)
        xy = self.obj - self.base
        return WS.render(Tm, toolbox(xy[0], xy[1], self.yaw, self.gz), self.gz, noise=0.002, rng=self.rng), WS.intrinsics(), Tm

    def step(self, dx, dy):
        self.t += 2.0
        self.base += [dx, dy]


@pytest.mark.parametrize("d", [0.0, 0.02, 0.07])
def test_servo_then_yaw_then_plan_for_the_toolbox(d):
    """The S5b chain for the toolbox: servo into the zone from the drone's error, read the handle yaw, plan with the roll."""
    z = np.array(T.zone(CLS))
    for k in range(8 if d else 1):
        ang = 2 * math.pi * k / 8
        yaw = math.radians(20 * k + 7)
        rig = ToolboxRig(z + d * np.array([math.cos(ang), math.sin(ang)]), yaw, seed=k)
        res = S.run(rig, CLS, prior_xy=tuple(z))
        assert res.ok, (d, k, res.code, res.log[-3:])
        true = rig.obj - rig.base
        assert np.linalg.norm(np.array(res.obs.xy) - true) < 0.01, (d, k)
        dep, K, Tm = rig.wrist_view()
        dec = TY.decide(dep, K, Tm, CLS, xy_hint=tuple(res.obs.xy))
        assert dec["ok"], (d, k, dec["why"])
        assert math.degrees(TY.circ_err(dec["yaw_est"]["yaw"], yaw, math.pi)) <= 3.0, (d, k)
        assert T.plan(CLS, tuple(res.obs.xy), roll=dec["roll"])["ok"], (d, k)
