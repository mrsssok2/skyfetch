"""ENU/FLU -> NED/FRD quaternion conversion used by the S3 external-vision bridge."""
import math

from skyfetch_core import frames as F


def _yaw_q(yaw):
    return (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))


def test_facing_east_and_north():
    q = F.quat_enu_flu_to_ned_frd(_yaw_q(0.0))                   # ENU yaw 0 = facing east
    assert abs(F.yaw_of(q) - math.pi / 2) < 1e-9                 # NED heading +90 deg = east
    q = F.quat_enu_flu_to_ned_frd(_yaw_q(math.pi / 2))           # facing north
    assert abs(F.yaw_of(q)) < 1e-9


def test_yaw_matches_scalar_conversion():
    for yaw in (-2.5, -1.0, 0.3, 1.7, 3.0):
        q = F.quat_enu_flu_to_ned_frd(_yaw_q(yaw))
        assert abs(F.wrap(F.yaw_of(q) - F.yaw_enu_to_ned(yaw))) < 1e-9
        assert abs(abs(q[0]) ** 2 + q[3] ** 2 - 1) < 1e-9 and abs(q[1]) < 1e-9 and abs(q[2]) < 1e-9   # level stays level


def _rp(q):
    w, x, y, z = q
    return math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), math.asin(2 * (w * y - z * x))


def test_roll_keeps_sign_pitch_flips():
    r = 0.2      # FLU +roll about forward x lifts the LEFT wing = right wing down = FRD +roll (same sign)
    roll, _ = _rp(F.quat_enu_flu_to_ned_frd((math.cos(r / 2), math.sin(r / 2), 0.0, 0.0)))
    assert abs(roll - r) < 1e-9
    p = 0.2      # FLU +pitch about left y = nose DOWN = FRD -pitch (FRD +pitch is nose up)
    _, pitch = _rp(F.quat_enu_flu_to_ned_frd((math.cos(p / 2), 0.0, math.sin(p / 2), 0.0)))
    assert abs(pitch + p) < 1e-9
