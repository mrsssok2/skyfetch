"""sim/worlds/skyfetch_lab*.sdf are generated from world_spec.py and match it (design.md §9.1)."""
import importlib.util
import xml.etree.ElementTree as ET
from pathlib import Path

from skyfetch_core import REPO_ROOT
from skyfetch_core import world_spec as W

spec = importlib.util.spec_from_file_location("gen_world", Path(REPO_ROOT) / "sim/gen_world.py")
gen = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gen)


def _boxes(path):
    world = ET.parse(path).getroot().find("world")
    out = {}
    for model in world.findall("model"):
        for link in model.findall("link"):
            size = link.find("collision/geometry/box/size")
            if size is None:
                continue
            cx, cy, cz = map(float, link.find("pose").text.split()[:3])
            sx, sy, sz = map(float, size.text.split())
            out[link.get("name")] = ((cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2), (cz - sz / 2, cz + sz / 2),
                                     link.find("sensor[@type='contact']") is not None)
    return world, out


def test_committed_worlds_are_up_to_date():
    for name, step in (("skyfetch_lab.sdf", 0.004), ("skyfetch_lab_1ms.sdf", 0.001)):
        p = Path(REPO_ROOT) / "sim/worlds" / name
        assert p.read_text() == gen.generate(step), f"{name} is stale: run sim/gen_world.py"


def test_world_matches_spec():
    world, boxes = _boxes(Path(REPO_ROOT) / "sim/worlds/skyfetch_lab.sdf")
    assert world.get("name") == "skyfetch_lab"
    assert float(world.find("physics/max_step_size").text) == 0.004
    walls = sorted(v[0] for k, v in boxes.items() if k.startswith("wall_"))
    want = sorted(W.wall_rects())
    assert len(walls) == len(want)
    for got, exp in zip(walls, want):
        assert all(abs(g - e) < 1e-3 for g, e in zip(got, exp))
    for k, (rect, (z0, z1), contact) in boxes.items():
        if k.startswith(("wall_", "lintel_")):
            assert contact, f"{k} has no contact sensor"
            assert abs(z1 - W.CEILING_M) < 1e-6
            assert z0 == 0.0 if k.startswith("wall_") else abs(z0 - 2.0) < 1e-6
    # each door centre is free below 2.0 m and covered by exactly one lintel above
    for d in W.DOORS:
        x, y = W.door_centre(d)
        assert W.dist_to_walls(x, y) >= 0.49
        over = [k for k, (r, _, _) in boxes.items() if k.startswith("lintel_") and r[0] <= x <= r[1] and r[2] <= y <= r[3]]
        assert len(over) == 1
    pad = boxes["pad"][0]
    assert abs((pad[0] + pad[1]) / 2 - W.PAD[0]) < 1e-6 and abs(pad[1] - pad[0] - W.PAD_SIZE_M) < 1e-6


def test_contact_sensors_publish_on_the_wall_contact_topic():
    """gz-sim's Contact system takes the topic from <contact><topic> and ignores a sensor-level <topic> (it then publishes
    on the scoped default topic): INC-2026-12-20-05, same cause as gurdy4 INC-2026-11-29-10."""
    for name in ("skyfetch_lab.sdf", "skyfetch_lab_1ms.sdf"):
        world = ET.parse(Path(REPO_ROOT) / "sim/worlds" / name).getroot().find("world")
        sensors = world.findall("model/link/sensor[@type='contact']")
        assert len(sensors) == 14
        for s in sensors:
            assert s.find("topic") is None, "sensor-level <topic> is ignored by the Contact system"
            assert s.find("contact/topic").text == gen.CONTACT_TOPIC
            assert s.find("contact/collision").text == s.get("name").replace("_contact", "_col")
