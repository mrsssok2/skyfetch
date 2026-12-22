"""Flag carry_cmd_smoothing (2026-12-22, cone drop d5 investigation): steer from a low-passed pose (tau
ugv.carry_smooth_tau_s) and slew-limit the command (ugv.carry_accel_mps2); arrival / door checks keep the raw pose.
TRIED, DID NOT HELP in the Gazebo rig (3 m diagonal cone carry, n=1: max swing 0.44 rad with smoothing vs 0.42 / 0.32
without, k_ct 8; 0.11 / 0.22 / 0.23 with k_ct 0): the swing builds at ~2 Hz in every setting. Default OFF and NOT
forced on; these tests only pin the filter's behaviour (results 2026-12-22_s7_build §8)."""
import math

import numpy as np
import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core.config import load_yaml
from skyfetch_core.walk_follow import Follower

U = load_yaml("mission.yaml")["ugv"]


def test_flag_default_off():
    assert yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))["carry_cmd_smoothing"] is False


def walk(smooth, sway=0.01, yaw_sway=0.03, offset0=0.0, T=30.0):
    """Kinematic robot along +x with a 2 Hz gait sway added to the measured pose; returns command vy band rms
    (1.5-3 Hz) and the final low-frequency offset."""
    kw = {"smooth_tau": U["carry_smooth_tau_s"], "accel": U["carry_accel_mps2"]} if smooth else {}
    f = Follower([(0.0, 0.0), (5.0, 0.0)], 0.08, 0.0, k_ct=8.0, **kw)
    x, y, dt, vys, ys = 0.0, offset0, 0.05, [], []
    for k in range(int(T / dt)):
        t = k * dt
        sx = sway * math.sin(2 * math.pi * 2.0 * t)
        vx, vy, _ = f.cmd(x, y + sx, yaw_sway * math.sin(2 * math.pi * 2.0 * t + 0.5), t)
        x, y = x + vx * dt, y + vy * dt
        vys.append(vy); ys.append(y)
    s = np.array(vys) - np.mean(vys); sp = np.abs(np.fft.rfft(s)) ** 2; fr = np.fft.rfftfreq(len(s), dt)
    band = math.sqrt(2 * sp[(fr >= 1.5) & (fr <= 3.0)].sum()) / len(s)
    return band, ys[-1]


def test_gait_sway_reaches_the_command_much_less():
    raw, _ = walk(False)
    smooth, _ = walk(True)
    assert smooth < raw / 3, (raw, smooth)


def test_a_real_offset_is_still_corrected():
    _, y_end = walk(True, sway=0.0, yaw_sway=0.0, offset0=0.05, T=40.0)
    assert abs(y_end) < 0.01


def test_command_slew_limited():
    f = Follower([(0.0, 0.0), (5.0, 0.0)], 0.08, 0.0, k_ct=8.0, smooth_tau=U["carry_smooth_tau_s"],
                 accel=U["carry_accel_mps2"])
    prev = (0.0, 0.0)
    for k in range(40):
        vx, vy, _ = f.cmd(0.004 * k, 0.0, 0.0, k * 0.05)
        assert math.hypot(vx - prev[0], vy - prev[1]) <= U["carry_accel_mps2"] * 0.05 + 1e-9
        prev = (vx, vy)


def test_off_unchanged():
    a = Follower([(0.0, 0.0), (5.0, 0.0)], 0.08, 0.0, k_ct=8.0)
    b = Follower([(0.0, 0.0), (5.0, 0.0)], 0.08, 0.0, k_ct=8.0)
    for k in range(10):
        assert a.cmd(0.01 * k, 0.02, 0.01, k * 0.05) == b.cmd(0.01 * k, 0.02, 0.01, k * 0.05)
