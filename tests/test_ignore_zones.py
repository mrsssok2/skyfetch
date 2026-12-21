"""User 2026-12-21: detections inside the drone pad or the hexapod home zone are ignored (the placement rules keep
every object >= 0.8 m from both centres; S4b: a 'green small_box' on the home-zone floor marker)."""
from skyfetch_core import frames
from skyfetch_core import grid as G
from skyfetch_core import world_spec as W
from skyfetch_core.config import load_yaml
from skyfetch_core.flight import Flight
from skyfetch_core.mission import Mission
from skyfetch_core.px4_mock import Px4Mock
from skyfetch_core.safety import SafetyFilter

CFG = load_yaml("mission.yaml")


def _m():
    fl = Flight(Px4Mock(frames.enu_to_ned((2.0, 2.0, 1.0))), SafetyFilter(), CFG)
    return Mission(fl, fl.safety, CFG, G.truth_grid())


def _feed(m, xy):
    pose = (xy[0] - 1.5, xy[1], 1.0, 0.0)                     # 1.5 m behind the point, facing it
    u, v, d = m.cam.project((xy[0], xy[1], 0.03), pose[:3], pose[3])
    m.on_detection("small_box", "green", u, v, d, pose=pose)


def test_zones_cover_the_pad_and_home_with_margin_inside_the_placement_rule():
    m = _m()
    mg = CFG["uav"]["detect_ignore_margin_m"]
    assert 0.0 < mg <= 0.5                                   # the rule keeps 0.8 m free around both centres
    for xy in [W.PAD, (W.PAD[0] + W.PAD_SIZE_M / 2 + mg - 0.01, W.PAD[1]), W.HOME, (0.96, 3.1),
               (W.HOME[0], W.HOME[1] + W.HOME_RADIUS_M + mg - 0.01)]:
        assert m.ignored_zone(xy), xy
    for xy in [(2.8, 2.6), (W.HOME[0], W.HOME[1] + 0.8), (W.PAD[0] + 0.8, W.PAD[1])]:
        assert not m.ignored_zone(xy), xy


def test_detections_in_the_zones_never_reach_the_tracker_and_are_counted():
    m = _m()
    for _ in range(5):
        _feed(m, (0.96, 3.1))                                # S4b home-marker false positive
        _feed(m, (1.0, 1.0))                                 # on the pad
    assert m.tracker.tracks == [] and m.ignored_detections == 10
    _feed(m, (2.8, 2.6))
    assert len(m.tracker.tracks) == 1
