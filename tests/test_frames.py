import math
import random

from skyfetch_core import frames as F


def test_documented_example():
    assert F.enu_to_ned((3, 1, 1.2)) == (1, 3, -1.2)


def test_round_trips():
    r = random.Random(1)
    for _ in range(200):
        v = (r.uniform(-9, 9), r.uniform(-9, 9), r.uniform(-3, 3))
        assert F.ned_to_enu(F.enu_to_ned(v)) == v
        assert F.frd_to_flu(F.flu_to_frd(v)) == v
        y = r.uniform(-math.pi, math.pi)
        assert abs(F.wrap(F.yaw_ned_to_enu(F.yaw_enu_to_ned(y)) - y)) < 1e-9


def test_yaw_conventions():
    assert abs(F.yaw_enu_to_ned(0.0) - math.pi / 2) < 1e-9          # facing East: NED heading 90 deg
    assert abs(F.yaw_enu_to_ned(math.pi / 2)) < 1e-9                 # facing North: heading 0
