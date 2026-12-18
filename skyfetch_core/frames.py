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
