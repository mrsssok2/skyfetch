"""S5c carry walk follower (design.md §12.19): reaches the end, holds the heading, never exceeds the carry limit."""
import math

import pytest

from skyfetch_core.walk_follow import Follower


def _sim(f, x, y, yaw, dt=0.1, n=2000):
    vmax = 0.0
    for _ in range(n):
        vx, vy, wz = f.cmd(x, y, yaw)
        vmax = max(vmax, math.hypot(vx, vy))
        if f.done:
            break
        c, s = math.cos(yaw), math.sin(yaw)
        x, y, yaw = x + (c * vx - s * vy) * dt, y + (s * vx + c * vy) * dt, yaw + wz * dt
    return x, y, yaw, vmax


def test_follows_an_l_path_at_constant_speed_and_holds_the_heading():
    f = Follower([(0, 0), (1, 0), (1, 1)], speed=0.08, yaw_hold=2.0, speed_max=0.08)
    x, y, yaw, vmax = _sim(f, 0.0, 0.0, 1.9)
    assert f.done and math.hypot(x - 1, y - 1) < 0.03
    assert abs(yaw - 2.0) < 0.05 and vmax <= 0.08 + 1e-9


def test_refuses_a_speed_above_the_carry_limit():
    with pytest.raises(ValueError):
        Follower([(0, 0), (1, 0)], speed=0.09, yaw_hold=0.0, speed_max=0.08)
