from skyfetch_core import s4b_report as R

OBJS = [{"class": "small_box", "color": "purple", "x": 5.3, "y": 2.9}, {"class": "can", "color": "yellow", "x": 2.8, "y": 2.6},
        {"class": "chair", "color": None, "x": 3.2, "y": 4.9}]
ASK = {"class": "small_box", "color": "purple"}


def test_detections_true_false_and_first_sight():
    dets = [{"t": 1, "name": "traffic_cone", "colour": None, "est_xy": [1, 1]},
            {"t": 2, "name": "small_box", "colour": "purple", "est_xy": [4.0, 4.0]},          # false, asked class+colour
            {"t": 3, "name": "small_box", "colour": "purple", "est_xy": [5.31, 2.92]},        # first true sight
            {"t": 4, "name": "can", "colour": "yellow", "est_xy": [2.82, 2.61]},
            {"t": 5, "name": "chair", "colour": None, "est_xy": [3.3, 4.8]},
            {"t": 6, "name": "can", "colour": "yellow", "est_xy": None}]
    r = R.classify_detections(dets, OBJS, ASK)
    assert r["true"] == 3 and r["false"] == 3 and r["false_by_class"] == {"traffic_cone": 1, "small_box": 1, "can": 1}
    assert [d["t"] for d in r["false_of_asked_class_and_colour"]] == [2] and r["first_true_sight_of_target"]["t"] == 3


def test_found_correctness():
    assert R.found_correct("FOUND", [5.31, 2.92], OBJS[0])["correct"]
    assert not R.found_correct("FOUND", [4.0, 4.0], OBJS[0])["correct"]
    assert not R.found_correct("NOT_FOUND", None, OBJS[0])["correct"]


def test_chair_clearance_uses_parts_above_the_gear():
    far = [[0, "X", 1.0, 1.0, 1.0]]
    assert not R.chair_clearance(far, (3.2, 4.9))["possible_contact"]
    over_seat = [[0, "X", 3.25, 4.9, 1.0]]                                   # over the seat (0.47 m), gear at 0.75
    r = R.chair_clearance(over_seat, (3.2, 4.9))
    assert r["possible_contact"] and r["min_horizontal_m_to_parts_above_gear"] < 0.38   # the 0.925 m back is 0.24 m away
    low = [[0, "X", 3.25, 4.9, 0.6]]                                         # descending: the seat counts too
    assert R.chair_clearance(low, (3.2, 4.9))["min_horizontal_m_to_parts_above_gear"] == 0.0


def test_run_report_on_a_saved_run_dir(tmp_path):
    import json
    import yaml
    sc = {"scenarios": [{"id": "x", "ask": {"class": "small_box", "color": "purple"}, "target": OBJS[0],
                         "distractors": OBJS[1:], "mannequin": None, "expect": "FETCHED"}]}
    (tmp_path / "scenario.yaml").write_text(yaml.safe_dump(sc))
    dets = [{"t": 1, "name": "small_box", "colour": "green", "est_xy": [0.96, 3.1]},          # home marker: ignored
            {"t": 2, "name": "small_box", "colour": "purple", "est_xy": [5.31, 2.9]}]
    (tmp_path / "explore.json").write_text(json.dumps({"result": "FOUND", "target": {"estimate_xy": [5.3, 2.92]},
                                                       "detector": {"detections": dets}, "trace": [[0, "X", 1, 1, 1.0]],
                                                       "ignored_detections": 1}))
    r = R.run_report(str(tmp_path))
    assert r["found"]["correct"] and r["detections_in_pad_home_zones"] == 1
    assert r["detections"]["false"] == 0 and r["detections"]["true"] == 1 and "chair_clearance" in r
