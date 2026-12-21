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


# ---- room-C dev prep (mock, 2026-12-21): target confirmed in the middle of a door crossing ------------------------
def test_target_seen_through_a_door_is_confirmed_only_after_the_crossing():
    """Mock, yellow mini_toolbox at (5.2, 7.2): the camera saw it through door B-C while the drone was crossing
    (6.00, 3.78); _found() held the drone IN the doorway, the door throat is blocked for open space, the escape could
    not leave it -> no_path_home, landed in the doorway. Now a crossing is never interrupted: confirmation waits
    for the exit point; the drone then returns and lands on the pad."""
    import skyfetch_mock.sim as S
    sc = {"id": "dev", "ask": {"class": "mini_toolbox", "color": "yellow"},
          "target": {"class": "mini_toolbox", "color": "yellow", "x": 5.2, "y": 7.2, "yaw_deg": 0},
          "distractors": [], "expect": "FETCHED"}
    keep = {}
    orig = S.MockSim.run_until

    def ru(self, cond, t_max):
        keep["s"] = self
        self.mission.ugv_client = None
        return orig(self, cond, t_max)
    S.MockSim.run_until = ru
    try:
        S.run_mission(sc, overrides={"door_align_crossing": True, "surface_clearance_planning": True,
                                     "door_passage_edges": True})
    finally:
        S.MockSim.run_until = orig
    m = keep["s"].mission
    names = [e[1] for e in m.events]
    assert "no_path_home" not in names
    assert m.result == FOUND
    t_conf = [e[0] for e in m.events if e[1] == "target_confirmed"][0]
    # not confirmed inside any door zone
    from skyfetch_core import world_spec as W
    xy = m.confirm_xy
    assert all(not (W.door_zone(n)[0] <= xy[0] <= W.door_zone(n)[1] and W.door_zone(n)[2] <= xy[1] <= W.door_zone(n)[3])
               for n in W.DOORS), (t_conf, xy)
    st = m.f.state()
    assert math.dist((st.x, st.y), (1.0, 1.0)) < 0.3 and st.landed


def test_flight_reports_a_door_crossing_in_progress():
    from skyfetch_core import frames
    from skyfetch_core.flight import Flight
    from skyfetch_core.px4_mock import Px4Mock
    from skyfetch_core.safety import SafetyFilter
    f = Flight(Px4Mock(frames.enu_to_ned((2.0, 2.0, 1.0))), SafetyFilter(), CFG)
    door = {"centre": (4.0, 2.0), "normal": (1.0, 0.0), "width": 1.0}
    f.path = [(2.8, 2.0, None, 0.04, "approach", door), (4.0, 2.0, 0.25, None, "door"), (5.2, 2.0, 0.25, None, "exit")]
    assert not f.in_door_crossing()                          # flying to the approach point: not yet
    f.path = f.path[1:]
    assert f.in_door_crossing()
    f.path = f.path[1:]
    assert f.in_door_crossing()                              # until the exit point is reached
    f.path = [(6.0, 2.0)]
    assert not f.in_door_crossing()
