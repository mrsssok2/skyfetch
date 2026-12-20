"""The ONLY place that converts between ROS (ENU world, FLU body) and PX4 (NED world, FRD body). docs/design.md §2.

ENU: x East, y North, z Up.      NED: x North, y East, z Down.      (map frame = ENU)
Example: hovering 1.2 m above map point (3, 1) is ENU (3, 1, 1.2) = NED (1, 3, -1.2).
Yaw: ENU yaw 0 = facing East (counter-clockwise positive); NED heading 0 = facing North (clockwise positive).
"""
from __future__ import annotations

import math


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def enu_to_ned(v):
    x, y, z = v
    return (y, x, -z)


def ned_to_enu(v):
    n, e, d = v
    return (e, n, -d)


def yaw_enu_to_ned(yaw: float) -> float:
    return wrap(math.pi / 2 - yaw)


def yaw_ned_to_enu(heading: float) -> float:
    return wrap(math.pi / 2 - heading)


def flu_to_frd(v):
    x, y, z = v
    return (x, -y, -z)


def frd_to_flu(v):
    return flu_to_frd(v)


# ---- quaternions (w, x, y, z) ---------------------------------------------------------------------------------------
_S = math.sqrt(0.5)
_Q_NED_ENU = (0.0, _S, _S, 0.0)        # rotation ENU -> NED (swap x/y, flip z)
_Q_FLU_FRD = (0.0, 1.0, 0.0, 0.0)      # rotation FRD -> FLU body (180 deg about x)


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def quat_enu_flu_to_ned_frd(q):
    """Attitude of a FLU body in ENU (ROS / Gazebo) -> attitude of the FRD body in NED (PX4 VehicleOdometry.q).
    Example: a drone facing east is identity in ENU and yaw +90 deg (east) in NED."""
    out = qmul(qmul(_Q_NED_ENU, q), _Q_FLU_FRD)
    return out if out[0] >= 0 else tuple(-v for v in out)


def yaw_of(q) -> float:
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
