"""Drone-only missions (S3: no ground robot) report FOUND when the target is confirmed, never ABORTED / NOT_FOUND
(user 2026-12-21: room-C run must report FOUND correctly). Geometric camera shared by mock and Gazebo node."""
import math
import random

import yaml

from skyfetch_core import geocam
from skyfetch_core import grid as G
from skyfetch_core.camera import Camera
from skyfetch_core.config import load_yaml
from skyfetch_core.mission import FOUND

CFG = load_yaml("mission.yaml")


def _sim(overrides, ugv=True, target=(6.6, 5.4)):
    import skyfetch_mock.sim as S
    sc = {"id": "t", "ask": {"class": "can", "color": "red"},
          "target": {"class": "can", "color": "red", "x": target[0], "y": target[1], "yaw_deg": 0},
          "distractors": [], "expect": "FETCHED"}
    keep = {}
    orig = S.MockSim.run_until

    def ru(self, cond, t_max):
        keep["sim"] = self
        if not ugv:
            self.mission.ugv_client = None                     # drone-only (S3)
        return orig(self, cond, t_max)
    S.MockSim.run_until = ru
    try:
        r = S.run_mission(sc, overrides=overrides)
    finally:
        S.MockSim.run_until = orig
    return r, keep["sim"]


def test_drone_only_mission_reports_found_and_lands_on_the_pad():
    on = {"door_align_crossing": True, "surface_clearance_planning": True, "door_passage_edges": True}
    r, sim = _sim(on, ugv=False)
    m = sim.mission
    assert m.result == FOUND and m.state == "DONE"
    est = m.target.mean
    assert math.dist(est[:2], (6.6, 5.4)) < 0.3
    ev = [e[1] for e in m.events]
    assert "target_confirmed" in ev and "search_incomplete" not in ev
    st = m.f.state()
    assert math.dist((st.x, st.y), (1.0, 1.0)) < 0.3 and st.landed


def test_with_a_ground_robot_the_fetch_path_is_unchanged():
    r, sim = _sim({}, ugv=True)
    assert sim.mission.result == "FETCHED"


def test_geocam_sees_an_object_in_the_footprint_and_not_through_walls():
    c = CFG["camera"]
    cam = Camera(c["width"], c["height"], c["hfov_rad"], c["pitch_down_rad"], c["range_m"])
    truth = G.truth_grid()
    occ = [v == G.OCC for v in truth.cells]
    rng = random.Random(0)
    obj = {"class": "can", "color": "red", "x": 6.6, "y": 5.4}
    hits = [geocam.detect(cam, obj, (5.6, 5.4, 1.0), 0.0, truth, occ, rng, 0.06) for _ in range(50)]
    assert sum(h is not None for h in hits) >= 35                           # ~90 % detection probability
    assert all(geocam.detect(cam, obj, (2.0, 2.0, 1.0), 0.0, truth, occ, rng, 0.06) is None for _ in range(20))
    assert all(geocam.detect(cam, obj, (6.6, 3.6, 1.0), 0.0, truth, occ, rng, 0.06) is None for _ in range(20))


def test_target_watch_records_first_sight_and_estimate():
    from skyfetch_core import frames
    from skyfetch_core.flight import Flight
    from skyfetch_core.mission import Mission
    from skyfetch_core.px4_mock import Px4Mock
    from skyfetch_core.safety import SafetyFilter
    fl = Flight(Px4Mock(frames.enu_to_ned((5.6, 5.4, 1.0))), SafetyFilter(), CFG)
    m = Mission(fl, fl.safety, CFG, G.truth_grid())
    m.ask = {"class": "can", "color": "red"}
    w = geocam.TargetWatch({"class": "can", "color": "red", "x": 6.6, "y": 5.4}, 0.06, G.truth_grid(),
                           random.Random(1))
    yaw = m.f.heading_enu()                                   # in Gazebo PX4's heading = ground truth (EV)
    obj = {"class": "can", "color": "red", "x": 5.6 + math.cos(yaw), "y": 5.4 + math.sin(yaw)}   # 1 m ahead
    w = geocam.TargetWatch(obj, 0.06, G.truth_grid(), random.Random(1))
    seen = [w.frame(10.0 + i, m, (5.6, 5.4, 1.0), yaw) for i in range(20)]
    assert any(seen) and w.first["t"] == 10.0 + seen.index(True)
    assert math.dist(w.first["estimate_xy"], (obj["x"], obj["y"])) < 0.15
    m.target = m.tracker.confirmed("can", "red")
    s = w.summary(m)
    assert s["detections"] == sum(seen) and s["error_m"] < 0.15 and s["true_xy"] == [obj["x"], obj["y"]]
