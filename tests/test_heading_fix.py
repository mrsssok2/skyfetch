"""Heading-lag fix (user 2026-12-21, decision 1 b + c; INC-2026-12-21-11). After fast LOOK turns (up to ~230 deg/s) PX4's
EKF2 heading lagged the external-vision heading by 2.5-3 deg for ~15 s, so detections 3-4 m away landed 0.11-0.17 m
to the side (d2 run 151902). Tests first:
  b) flag vision_heading_detections: a detection is placed with the VISION heading interpolated at the image timestamp
     (the same source PX4's position already comes from), not PX4's estimate;
  c) flag yaw_rate_cap: every heading we command is ramped at <= uav.yaw_rate_max_dps (90)."""
import math

import yaml

from skyfetch_core import REPO_ROOT, frames
from skyfetch_core import perception as P


def _flags():
    return yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))


def test_flags_default_off_and_the_cap_is_90_deg_s():
    f = _flags()
    assert f["vision_heading_detections"] is False and f["yaw_rate_cap"] is False
    assert yaml.safe_load(open(REPO_ROOT / "config" / "mission.yaml"))["uav"]["yaw_rate_max_dps"] == 90.0


def test_yaw_history_interpolates_at_the_image_time_across_the_wrap():
    h = P.YawHistory()
    h.add(10.00, math.pi - 0.02)
    h.add(10.02, -math.pi + 0.02)                      # +0.04 rad across +-pi
    y = h.at(10.01)
    assert abs(frames.wrap(y - math.pi)) < 1e-9
    assert h.at(10.2) is None and h.at(9.0) is None   # no sample within max_dt: no pose (detection skipped)


def test_detection_pose_takes_the_vision_heading_only_with_the_flag():
    px4 = (2.4, 1.2, 0.95, 0.50)
    assert P.detection_pose(px4, 0.45, use_vision_heading=True) == (2.4, 1.2, 0.95, 0.45)
    assert P.detection_pose(px4, 0.45, use_vision_heading=False) == px4
    assert P.detection_pose(px4, None, use_vision_heading=True) is None    # no vision heading at that time: skip


def test_the_d2_bias_disappears_with_the_vision_heading():
    """Optical depth 3.5 m (camera 0.6 rad down: ~2.9 m horizontal) with a 2.6 deg heading error lands
    2.9 * tan(2.6 deg) ~ 0.13 m to the side; with the vision heading 0."""
    from skyfetch_core.camera import Camera
    cam = Camera(mount=(0.12, 0.0, 0.05))
    true_yaw, px4_yaw = 0.42, 0.42 + math.radians(2.6)
    body = (2.4, 1.2, 0.95)
    tgt = cam.backproject(cam.width / 2, cam.height / 2, 3.5, body, true_yaw)       # the truth
    bad = cam.backproject(cam.width / 2, cam.height / 2, 3.5, body, px4_yaw)
    pose = P.detection_pose(body + (px4_yaw,), true_yaw, True)
    good = cam.backproject(cam.width / 2, cam.height / 2, 3.5, pose[:3], pose[3])
    assert math.dist(bad[:2], tgt[:2]) > 0.12 and math.dist(good[:2], tgt[:2]) < 1e-9


def _flight(overrides):
    from skyfetch_mock.sim import MockSim
    sim = MockSim([], overrides=overrides)
    return sim


def test_commanded_yaw_is_ramped_at_most_90_deg_s_with_the_flag():
    from skyfetch_core.flight import Flight
    from skyfetch_core.px4_mock import Px4Mock
    from skyfetch_core.safety import SafetyFilter
    from skyfetch_core.config import load_yaml, safety as load_safety
    cfg = load_yaml("mission.yaml")
    for on in (True, False):
        px4 = Px4Mock((0.0, 0.0, -1.0))
        f = Flight(px4, SafetyFilter(load_safety()), cfg, overrides={"yaw_rate_cap": on})
        f.mode, f.carrot, f.path_z = "hold", [0.0, 0.0, 1.0], 1.0
        f.set_yaw(math.pi * 0.9)
        sent, t, dt = [], 0.0, 0.05
        for _ in range(60):
            f.tick(t, dt)
            sent.append(frames.yaw_ned_to_enu(px4.sp_heading))
            t += dt
        steps = [abs(frames.wrap(b - a)) for a, b in zip(sent, sent[1:])]
        first = abs(frames.wrap(sent[0] - frames.yaw_ned_to_enu(0.0)))
        if on:
            assert max(steps + [first]) <= math.radians(90) * dt + 1e-9
            assert abs(frames.wrap(sent[-1] - math.pi * 0.9)) < 1e-6      # reached in 1.8 s < 3 s
        else:
            assert abs(frames.wrap(sent[0] - math.pi * 0.9)) < 1e-9        # off: the old step command
