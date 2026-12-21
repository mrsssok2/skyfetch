"""S5b wrist-camera visual servo (flag ugv_visual_servo, default off; user-approved plan 2026-12-21). gurdy3's
visual_servo / object3d / low_obstacles (unchanged copies) driven by skyfetch_core.servo with OUR top-down zones and view
poses; synthetic wrist frames (skyfetch_core.wrist_sim, 2 mm depth noise) from a simulated rig with teleport steps."""
import math

import numpy as np
import pytest

from skyfetch_core import grasp_topdown as T
from skyfetch_core import servo as S
from skyfetch_core import wrist_sim as WS

SPEC = {"can": (0.033, 0.12), "mini_extinguisher": (0.025, 0.15), "small_box": ("box", 0.05), "mini_cone": ("cone", 0.10)}


class FakeRig:
    """Robot base at the world origin, yaw 0; the object at a fixed world xy. step(dx, dy) moves the base exactly."""

    def __init__(self, cls, obj_base_xy, rng_seed=0):
        self.cls = cls
        self.obj = np.array(obj_base_xy, float)          # object in the INITIAL base frame = world here
        self.base = np.zeros(2)
        self.t = 0.0
        self.rng = np.random.default_rng(rng_seed)
        a, robot = T.load()
        self.a, self.gz = a, T.A.ground_z(robot)
        self.q = np.array(S.view_q(cls))
        self.steps = []

    def now(self):
        return self.t

    def wrist_view(self):
        self.t += 0.5
        r, h = SPEC[self.cls]
        Tm = T.A.T_base_wrist_optical(self.a, self.q)
        xy = self.obj - self.base
        if r == "cone":                                   # Gazebo collision model: plate + 3 stacked cylinders
            obs = [{"box": (xy[0] - 0.04, xy[0] + 0.04, xy[1] - 0.04, xy[1] + 0.04, self.gz, self.gz + 0.008)},
                   {"cyl": (xy[0], xy[1], 0.030, 0.039)}, {"cyl": (xy[0], xy[1], 0.0205, 0.070)},
                   {"cyl": (xy[0], xy[1], 0.0108, 0.100)}]
        else:
            obs = [{"box": (xy[0] - h / 2, xy[0] + h / 2, xy[1] - h / 2, xy[1] + h / 2, self.gz, self.gz + h)} if r == "box"
                   else {"cyl": (xy[0], xy[1], r, h)}]
        dep = WS.render(Tm, obs, self.gz, noise=0.002, rng=self.rng)
        return dep, WS.intrinsics(), Tm

    def step(self, dx, dy):
        self.t += 2.0
        self.base += [dx, dy]
        self.steps.append((dx, dy))


@pytest.mark.parametrize("cls", ["can", "mini_extinguisher", "small_box", "mini_cone"])
@pytest.mark.parametrize("d", [0.0, 0.02, 0.07])
def test_servo_brings_the_object_into_the_zone_from_the_drones_errors(cls, d):
    z = np.array(T.zone(cls))
    for k in range(8 if d else 1):
        ang = 2 * math.pi * k / 8
        true = z + d * np.array([math.cos(ang), math.sin(ang)])
        rig = FakeRig(cls, true, rng_seed=k)
        res = S.run(rig, cls, prior_xy=tuple(z))                 # the robot believes the object is at the zone
        assert res.ok, (cls, d, k, res.code, res.log[-3:])
        est = np.array(res.obs.xy)
        assert np.linalg.norm(est - (true - rig.base)) < 0.01, (cls, d, k)   # servo estimate vs truth (base frame)
        assert T.plan(cls, tuple(est))["ok"]                     # and the grasp is plannable there
        assert np.linalg.norm((true - rig.base) - z) <= 0.04 + 0.01   # the object ended within the arm-adjust tolerance


def test_view_poses_are_within_the_limits_with_margin_and_collision_free():
    a, robot = T.load()
    for cls in SPEC:
        q = np.array(S.view_q(cls))
        lo_hi = [a.limits[n] for n in T.A.ARM_JOINTS]
        assert all(lo + S.LIMIT_MARGIN - 1e-9 <= v <= hi - S.LIMIT_MARGIN + 1e-9 for v, (lo, hi) in zip(q, lo_hi)), (cls, q)
        assert T.A.collision_free(a, q, robot, T.A.ground_z(robot), opening=0.08)


def test_flag_default_off_and_the_gurdy3_copy_is_not_modified():
    import yaml
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    assert yaml.safe_load((root / "config" / "flags.yaml").read_text())["ugv_visual_servo"] is False
    import subprocess
    for f in ("visual_servo.py", "low_obstacles.py", "vision/object3d.py", "vision/transforms.py", "arm.py"):
        ours = (root / "third_party/gurdy_core/gurdy_core" / f).read_text()
        theirs = subprocess.run(["git", "-C", str(Path.home() / "projects/gurdy3"), "show", f"10c0ea8:gurdy_core/gurdy_core/{f}"],
                                capture_output=True, text=True).stdout
        if theirs:                                               # gurdy3 present on this machine: byte-identical copy
            assert ours == theirs, f


def test_small_box_grasp_height_keeps_the_floor_margin():
    """small_box: the gurdy3 rule (3.0 cm) leaves the finger tips 4 mm above the floor (< the 5 mm margin, unchanged):
    no zone. At 3.5 cm a zone exists and every waypoint keeps the unchanged margin."""
    a, robot = T.load()
    assert T.grasp_h("small_box") == 0.035
    p = T.plan("small_box", T.zone("small_box"))
    assert p["ok"]
    gz = T.A.ground_z(robot)
    for q in p["waypoints"]:
        assert T.A.collision_free(a, np.array(q), robot, gz, margin=0.005, opening=p["opening"])


def test_mini_cone_grasp_height_clears_the_wide_lower_step():
    """mini_cone (S7 readiness): collision model = base plate + cylinders r 0.030 (to 0.039 m), r 0.0205 (to 0.070),
    r 0.0108 (to 0.100). Our rule (top - 2 cm = 0.08) would grip only the 2.2 cm tip; gurdy3's 0.05 is a SIDE grasp
    (top-down, its finger tips would sit at 0.03 m beside the 6 cm step, opening 0.06 = the step's width). 0.065: tips
    (2 cm below the grasp centre) 6 mm above the step, pads on the middle cylinder; a zone exists."""
    assert T.grasp_h("mini_cone") == 0.065
    assert T.grasp_h("mini_cone") - 0.02 >= 0.039 + 0.005
    assert T.plan("mini_cone", T.zone("mini_cone"))["ok"]
