import math

import pytest

from skyfetch_core import grid as G
from skyfetch_core import s4_eval as E
from skyfetch_core.camera import Camera
from skyfetch_core.config import load_yaml

CC = load_yaml("mission.yaml")["camera"]
CAM = Camera(CC["width"], CC["height"], CC["hfov_rad"], CC["pitch_down_rad"], CC["range_m"], tuple(CC["mount_xyz"]))
TRUTH = G.truth_grid()
OBJS = E.objects([{"class": "small_box", "color": "purple", "x": 5.3, "y": 2.9},
                  {"class": "chair", "color": None, "x": 3.2, "y": 4.9},
                  {"class": "mini_toolbox", "color": "red", "x": 2.8, "y": 5.2}])


def _facing(o, d):
    """Body pose so that the camera is d m (horizontal) from object o, facing it (west) from the +x side."""
    return (o["x"] + d + CAM.mount[0], o["y"], 1.0), math.pi


def test_visibility_range_walls_and_chair_occlusion():
    sb = OBJS[0]
    pos, yaw = _facing(sb, 1.5)
    vis = E.visible(CAM, OBJS, pos, yaw, TRUTH)
    assert [o["class"] for o, _ in vis] == ["small_box"]
    pos, yaw = _facing(sb, 0.3)                      # too close: below the image
    assert E.visible(CAM, OBJS, pos, yaw, TRUTH) == []
    # behind the A-B wall (x = 4, y 2.9 is not in the door span 1.5-2.5): camera in room A looking east
    assert E.visible(CAM, OBJS, (3.2, 2.9, 1.0), 0.0, TRUTH) == []
    # the toolbox seen from the east, with the chair (3.2, 4.9) in between: occluded
    tb = OBJS[2]
    assert E.occluded((3.6, 4.85, 1.0), (tb["x"], tb["y"], 0.04), [OBJS[1]], skip=tb) is True
    assert E.occluded((2.8, 6.5, 1.0), (tb["x"], tb["y"], 0.04), [OBJS[1]], skip=tb) is False


def test_matching_recall_false_positives_confusion_and_position_error():
    sb = OBJS[0]
    pos, yaw = _facing(sb, 1.5)
    vis = E.visible(CAM, OBJS, pos, yaw, TRUTH)
    (_, (u, v, d)), = vis
    dets = [{"name": "small_box", "colour": "purple", "u": u + 2, "v": v - 1, "depth": d, "score": 0.8,
             "box": (u - 8, v - 8, u + 8, v + 8)},
            {"name": "can", "colour": "yellow", "u": 20, "v": 20, "depth": 2.0, "score": 0.5, "box": (10, 10, 30, 30)}]
    rec = E.score_frame(CAM, OBJS, vis, dets, pos, yaw)
    assert rec["hits"] == [{"class": "small_box", "dist": pytest.approx(1.5, abs=0.01), "colour_ok": True,
                            "err_xy": pytest.approx(rec["hits"][0]["err_xy"]), "score": 0.8}]
    assert rec["hits"][0]["err_xy"] < 0.03 and rec["misses"] == [] and len(rec["false_pos"]) == 1
    wrong = [dict(dets[0], name="mini_cone")]
    rec2 = E.score_frame(CAM, OBJS, vis, wrong, pos, yaw)
    assert rec2["hits"] == [] and rec2["misses"][0]["class"] == "small_box" and rec2["confusions"] == [("small_box", "mini_cone")]


def test_summary_bands():
    recs = [{"hits": [{"class": "can", "dist": 0.9, "colour_ok": True, "err_xy": 0.05, "score": 0.9}],
             "misses": [{"class": "can", "dist": 3.2}], "false_pos": [{"name": "box"}], "confusions": []},
            {"hits": [], "misses": [], "false_pos": [], "confusions": []}]
    s = E.summary(recs)
    assert s["frames"] == 2 and s["false_pos_per_frame"] == 0.5
    assert s["recall"]["can"]["0.5-1.5"] == {"hit": 1, "visible": 1} and s["recall"]["can"]["2.5-3.5"] == {"hit": 0, "visible": 1}
    assert s["colour_accuracy"] == {"ok": 1, "n": 1} and s["err_xy"]["n"] == 1


def test_viewpoints_are_valid_and_face_their_object():
    import yaml
    from pathlib import Path
    from skyfetch_core import world_spec as W
    objs = E.objects(yaml.safe_load((Path(__file__).parent / "dev" / "s4_dev_v1.yaml").read_text())["objects"])
    vps = E.viewpoints(objs, TRUTH, CAM, n_random=40, seed=1)
    aimed = [v for v in vps if v["aim"] is not None]
    rnd = [v for v in vps if v["aim"] is None]
    assert len(rnd) == 40 and 150 <= len(aimed) <= 6 * 7 * 8
    for v in vps:
        x, y, z = v["pos"]
        assert 0.3 <= x <= 7.7 and 0.3 <= y <= 7.7 and z == 1.0
        assert W.dist_to_walls(x, y) >= 0.35
        assert math.hypot(x - 3.2, y - 4.9) >= 0.5                  # clear of the chair
    for v in aimed:
        o = objs[v["aim"]]
        c = CAM.mounted(v["pos"], v["yaw"])
        bearing = math.atan2(o["y"] - c[1], o["x"] - c[0])
        assert abs((bearing - v["yaw"] + math.pi) % (2 * math.pi) - math.pi) < 1e-6
        assert abs(math.hypot(o["x"] - c[0], o["y"] - c[1]) - v["dist"]) < 1e-6
    assert E.viewpoints(objs, TRUTH, CAM, n_random=40, seed=1) == vps          # seeded: repeatable
