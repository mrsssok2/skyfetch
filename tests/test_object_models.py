"""Every class and colour of the mission brief (§3), every large object and the mannequin has a Gazebo model
(user 2026-12-22). Small models are unchanged gurdy3 copies; large ones + mannequin are generated from gurdy3's part
lists (sim/gen_objects.py) and must stay what the generator writes."""
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest

from skyfetch_core import REPO_ROOT
from skyfetch_core import object_models as OM

BRIEF = (REPO_ROOT / "docs" / "heldout_mission_format.md").read_text()


def test_small_colours_match_the_brief_table():
    for cls, cols in OM.SMALL.items():
        row = [ln for ln in BRIEF.splitlines() if ln.startswith(f"| `{cls}` |")]
        assert row, cls
        assert set(re.split(r",\s*", row[0].split("|")[2].strip())) == set(cols), cls


def test_large_classes_match_the_brief():
    line = [ln for ln in BRIEF.splitlines() if "Large objects" in ln][0]
    for c in OM.LARGE:
        assert f"`{c}`" in line, c


@pytest.mark.parametrize("cls,color,name", OM.all_models(), ids=[m[2] for m in OM.all_models()])
def test_model_exists_and_parses(cls, color, name):
    d = OM.MODELS / name
    sdf = ET.parse(d / "model.sdf").getroot()
    ET.parse(d / "model.config")
    m = sdf.find("model")
    assert m is not None and m.get("name") == name
    assert m.findall(".//collision"), "no collision: lidar / contact sensors would not see it"
    for u in m.iter("uri"):
        assert (d / u.text).exists(), u.text


def test_generated_models_are_up_to_date(tmp_path):
    before = {p: p.read_bytes() for n in ("large_box", "large_barrel", "large_fire_extinguisher", "large_traffic_cone",
                                          "large_toolbox", "mannequin") for p in (OM.MODELS / n).rglob("*") if p.is_file()}
    subprocess.run([sys.executable, str(REPO_ROOT / "sim" / "gen_objects.py")], check=True, capture_output=True)
    after = {p: p.read_bytes() for p in before}
    assert before == after


def test_box_is_the_brief_carton_and_mannequin_is_person_sized():
    from third_party.gurdy_vision import objects as GO
    import importlib.util
    spec = importlib.util.spec_from_file_location("gen", REPO_ROOT / "sim" / "gen_objects.py")
    gen = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(gen)
    fp = GO.footprint("box", 1.0, gen.VARIANTS["box"])
    assert fp[0] == pytest.approx(0.303, abs=0.005) and fp[2] == pytest.approx(0.303, abs=0.005)
    assert GO.footprint("mannequin")[2] >= 1.6


def test_model_name_rejects_unknown_colours():
    with pytest.raises(KeyError):
        OM.model_name("can", "purple")
    assert OM.model_name("chair") == "chair_brown"


@pytest.mark.parametrize("cls,color,name", OM.all_models(), ids=[m[2] for m in OM.all_models()])
def test_no_mesh_collisions(cls, color, name):
    """INC-2026-12-22-03: a mesh collision (generated traffic cone) segfaulted gz-sim (DART/ODE OdeMesh::fillArrays)."""
    m = ET.parse(OM.MODELS / name / "model.sdf").getroot()
    for c in m.iter("collision"):
        assert c.find(".//mesh") is None, name


def test_mannequin_publishes_its_pose_fast():
    """INC-2026-12-22-07: the people input reads /model/mannequin/pose_static (20 Hz, sim-time stamped)."""
    m = ET.parse(OM.MODELS / "mannequin" / "model.sdf").getroot().find("model")
    p = [x for x in m.findall("plugin") if "PosePublisher" in x.get("name", "")]
    assert p and p[0].findtext("static_publisher") == "true" and float(p[0].findtext("static_update_frequency")) >= 20
