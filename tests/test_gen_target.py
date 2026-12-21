import importlib.util
import xml.etree.ElementTree as ET
from pathlib import Path

from skyfetch_core import world_spec as W
from skyfetch_core.geocam import POINT_H

spec = importlib.util.spec_from_file_location("gen_target", Path(__file__).resolve().parents[1] / "sim/gen_target.py")
gt = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gt)


def test_every_small_object_and_allowed_colour_generates_valid_sdf_with_the_camera_point_at_its_centre():
    assert set(POINT_H) == set(W.SMALL)
    for cls, (colors, _mass) in W.SMALL.items():
        assert abs(gt.spawn_z(cls) - POINT_H[cls]) < 1e-9, cls
        for color in colors:
            ET.fromstring(gt.sdf(cls, color).split("?>", 1)[1])


def test_yellow_mini_toolbox():
    s = gt.sdf("mini_toolbox", "yellow")
    assert "<size>0.12 0.07 0.08</size>" in s and "0.95 0.85 0.05" in s and gt.spawn_z("mini_toolbox") == 0.04
