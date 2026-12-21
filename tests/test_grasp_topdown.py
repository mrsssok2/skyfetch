"""S5a minimal top-down grasp (flag ugv_topdown_grasp, default off; user-approved plan 2026-12-21)."""
import math

import numpy as np
import pytest
import yaml
from pathlib import Path

from skyfetch_core import grasp_topdown as T
from skyfetch_core import world_spec as W

DEV = yaml.safe_load((Path(__file__).parent / "dev" / "s5a_dev_v1.yaml").read_text())


@pytest.mark.parametrize("cls", ["can", "mini_extinguisher"])
def test_plan_waypoints_reach_their_targets_within_limits_and_collision_free(cls):
    a, robot = T.load()
    zone = T.zone(cls)
    for off in [(0, 0)] + T.MODE_B_OFFSETS:
        xy = (zone[0] + off[0], zone[1] + off[1])
        p = T.plan(cls, xy)
        assert p["ok"], (cls, off, p["reason"])
        for q, tgt in zip(p["waypoints"], p["targets"]):
            gc = T.A.fk(a, np.asarray(q))["Gc"]
            assert np.linalg.norm(gc - np.asarray(tgt)) < 1e-3
            assert T.A.within_limits(a, q) and T.A.collision_free(a, q, robot, T.A.ground_z(robot), opening=p["opening"])
        tg = p["targets"]
        assert tg[0][2] - tg[p["i_grasp"]][2] == pytest.approx(T.PREGRASP)          # pre-grasp straight above
        assert tg[-1][2] - tg[p["i_grasp"]][2] == pytest.approx(T.LIFT)              # lift 5 cm


def test_grasp_height_and_opening():
    assert T.grasp_h("can") == pytest.approx(0.10) and T.grasp_h("mini_extinguisher") == pytest.approx(0.13)
    assert T.plan("can", T.zone("can"))["opening"] == pytest.approx(0.08)


@pytest.mark.parametrize("o", DEV["objects"])
def test_robot_placement_at_the_users_dev_positions(o):
    pl = T.place(o)
    assert pl is not None and pl["clearance"] >= T.MARGIN
    bx, by = T.world_to_base((pl["x"], pl["y"], pl["yaw"]), (o["x"], o["y"]))
    assert (bx, by) == pytest.approx(T.zone(o["class"]), abs=1e-6)
    # mode B: the robot is placed on the ESTIMATE; the true object is off by the offset
    off = T.MODE_B_OFFSETS[0]
    plb = T.place(o, estimate_offset=off)
    bx, by = T.world_to_base((plb["x"], plb["y"], plb["yaw"]), (o["x"] + off[0], o["y"] + off[1]))
    assert (bx, by) == pytest.approx(T.zone(o["class"]), abs=1e-6)


def test_mode_b_offsets_have_the_drones_measured_size():
    assert len(T.MODE_B_OFFSETS) == 5
    assert all(math.hypot(*o) == pytest.approx(0.02, abs=1e-9) for o in T.MODE_B_OFFSETS)


def test_outcome_classification():
    z0 = 0.06
    up = [z0 + 0.05] * 5
    assert T.classify(z0, up, up).outcome == "success"
    assert T.classify(z0, [z0 + 0.005] * 5, [z0] * 5).outcome == "missed"
    assert T.classify(z0, up, [z0 + 0.05, z0 + 0.02, z0 + 0.03]).outcome == "slipped"
    assert T.classify(z0, up, [z0 + 0.05, z0 + 0.001]).outcome == "dropped"
    assert T.classify(z0, up, up, xy_rest=(0, 0), xy_at_close=(0.05, 0)).knocked


def test_flag_default_off():
    flags = yaml.safe_load((Path(__file__).resolve().parents[1] / "config" / "flags.yaml").read_text())
    assert flags["ugv_topdown_grasp"] is False
