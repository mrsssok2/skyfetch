"""Flag slam_mapping_only (user 2026-12-20, after explore run 5 confirmed INC-2026-12-20-12: slam_toolbox's loop
closure matched room B to the identical room A and moved map->odom by 4.0 m; scan matching also moved it up to
0.49 m / 7.4 deg although the odometry is exact). ON: slam_toolbox only draws the map at the pose from the
external-vision source (PX4 EV = simulator ground truth): no scan matching, no loop closure.
LIMIT: the pose comes from the simulator; a real drone would need VIO / visual odometry."""
import re
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
CFG = ROOT / "ros2_ws/src/skyfetch_bringup/config"
RUN = (ROOT / "scripts/s3_run.sh").read_text()
FLAGS = yaml.safe_load((ROOT / "config/flags.yaml").read_text())


def _params(name):
    return yaml.safe_load((CFG / name).read_text())["slam_toolbox"]["ros__parameters"]


def test_overlay_turns_off_exactly_scan_matching_and_loop_closure():
    over = _params("uav_slam_mapping_only.yaml")
    assert over == {"use_scan_matching": False, "do_loop_closing": False}


def test_base_config_is_unchanged_when_the_flag_is_off():
    base = _params("uav_slam_toolbox.yaml")
    assert base["use_scan_matching"] is True and base["do_loop_closing"] is True
    assert base["odom_frame"] == "uav/odom" and base["mode"] == "mapping"


def test_run_script_adds_the_overlay_only_with_the_flag():
    assert "uav_slam_mapping_only.yaml" in RUN
    m = re.search(r'if \[ "\$\{SLAM_MAPPING_ONLY:-(\w+)\}" = true \]', RUN)
    assert m, "s3_run.sh must select the overlay on SLAM_MAPPING_ONLY=true"


def test_run_script_env_defaults_equal_the_flag_defaults():
    for env, flag in (("DOOR_ALIGN", "door_align_crossing"), ("SURFACE_CLEAR", "surface_clearance_planning"),
                      ("SLAM_MAPPING_ONLY", "slam_mapping_only"), ("DOOR_EDGES", "door_passage_edges"),
                      ("YOLO", "yolo_detector"), ("LOW_OBST", "low_obstacle_layer")):
        defaults = set(re.findall(r"\$\{" + env + r":-(\w+)\}", RUN))
        assert defaults == {str(FLAGS[flag]).lower()}, (env, defaults, FLAGS[flag])


def test_run_script_refuses_to_fly_if_slam_does_not_confirm_both_off():
    assert "ros2 param get /slam_toolbox $p" in RUN and "do_loop_closing" in RUN
    assert "Boolean value is: False" in RUN and "exit 7" in RUN
