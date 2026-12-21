"""S5c drop check from the robot's own sensors (design.md §12.19). Frames like the Gazebo walk probe
(results/s5a/grasp_walk_s5a_dev_v1_20261221T132223): a held object sits inside the wrist camera's 7 cm near clip and
blanks the image centre (no depth); a dropped object lies below the gripper and shows up NEARER than the floor; an
empty gripper sees the floor."""
import numpy as np

from skyfetch_core import held_check as HC

K = (160.0, 160.0, 160.0, 120.0)
T = np.eye(4)
FLOOR = 0.19


def frame(blank_frac=0.0, near=None, seed=0):
    rng = np.random.default_rng(seed)
    d = FLOOR + rng.normal(0, 0.002, (240, 320))
    H, W = d.shape
    roi = d[H // 2 - 30:H // 2 + 30, W // 2 - 30:W // 2 + 30]
    n = int(round(blank_frac * roi.size))
    roi.flat[:n] = np.inf
    if near is not None:
        roi.flat[n:n + 400] = near
    return d


def test_held_object_blanks_the_centre():
    assert HC.check(frame(1.0), K, T, "can", fingers=[0.033, 0.033])["held"]
    assert HC.check(frame(0.75), K, T, "can", fingers=[0.033, 0.033])["held"]


def test_dropped_object_below_the_gripper_is_not_held_even_if_partly_blank():
    assert not HC.check(frame(0.65, near=0.075), K, T, "can", fingers=[0.033, 0.033])["held"]
    assert not HC.check(frame(0.0, near=0.087), K, T, "mini_extinguisher", fingers=[0.025, 0.025])["held"]


def test_empty_gripper_sees_the_floor():
    assert not HC.check(frame(0.0), K, T, "can", fingers=[0.033, 0.033])["held"]


def test_fingers_closed_means_not_held_whatever_the_camera_shows():
    assert not HC.check(frame(1.0), K, T, "can", fingers=[0.0, 0.0])["held"]
