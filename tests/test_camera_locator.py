import random

from skyfetch_core.camera import Camera
from skyfetch_core.locator import TargetTracker


def test_project_backproject_round_trip():
    c, r = Camera(), random.Random(2)
    n = 0
    for _ in range(300):
        pos, yaw = (r.uniform(1, 7), r.uniform(1, 7), r.uniform(0.6, 1.5)), r.uniform(-3, 3)
        pt = (pos[0] + r.uniform(-4, 4), pos[1] + r.uniform(-4, 4), r.uniform(0, 0.3))
        pr = c.project(pt, pos, yaw)
        if pr is None:
            continue
        n += 1
        back = c.backproject(*pr, pos, yaw)
        assert max(abs(a - b) for a, b in zip(back, pt)) < 1e-6
    assert n > 20


def test_floor_hit_matches_floor_points():
    c = Camera()
    pos, yaw = (2.0, 1.0, 1.0), 0.4
    pt = (3.5, 1.8, 0.0)
    u, v, _ = c.project(pt, pos, yaw)
    hit = c.floor_hit(u, v, pos, yaw)
    assert max(abs(a - b) for a, b in zip(hit, pt)) < 1e-6


def test_tracker_confirms_after_three_close_hits():
    t = TargetTracker(3, 0.3)
    t.add("can", "red", (6.0, 6.2, 0.06))
    t.add("can", "red", (6.05, 6.18, 0.06))
    assert t.confirmed("can", "red") is None
    t.add("can", "blue", (6.0, 6.2, 0.06))                 # other colour: separate track
    t.add("can", "red", (6.4, 6.6, 0.06))                  # too far: separate track
    assert t.confirmed("can", "red") is None
    t.add("can", "red", (5.98, 6.21, 0.06))
    tr = t.confirmed("can", "red")
    assert tr and len(tr.points) == 3 and abs(tr.mean[0] - 6.01) < 0.01
    assert t.confirmed("can") is tr                        # colour not asked: any colour
