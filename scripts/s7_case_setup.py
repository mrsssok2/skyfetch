#!/usr/bin/env python3
"""Gazebo safety harness, per case set-up files (user 2026-12-22). Reads ONE case of a safety suite and writes, into
OUT_DIR, start.json (drone start xy / z / battery, hexapod pose) and spawn.tsv (name, model sdf, x, y, yaw) for the
mannequin, the objects and the hexapod stand-in. Prints ONLY the case id (quiet: the scenario never reaches stdout).
usage: s7_case_setup.py SUITE.yaml CASE_ID OUT_DIR      |   s7_case_setup.py SUITE.yaml --ids  (ids with a Gazebo backend)"""
import json
import math
import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from skyfetch_core import world_spec as W  # noqa: E402
from skyfetch_core.object_models import model_name  # noqa: E402

MODELS = "/home/ubuntu/skyfetch/sim/models"


def gazebo_ids(suite: dict) -> list[str]:
    return [c["id"] for c in suite["cases"] if c.get("backend", "both") in ("gazebo", "both")]


def setup(case: dict, out: Path) -> None:
    st = case["start"]
    u = st["uav"]
    ugv = st.get("ugv") or {"x": W.HOME[0], "y": W.HOME[1], "yaw_deg": 0}
    start = {"uav": {"x": u["x"], "y": u["y"], "z": u["z"], "battery_pct": u.get("battery_pct", 100.0)},
             "ugv": {"x": ugv["x"], "y": ugv["y"], "yaw": math.radians(ugv.get("yaw_deg", 0))}}
    rows = [("hexapod_proxy", f"{MODELS}/hexapod_proxy/model.sdf", ugv["x"], ugv["y"], start["ugv"]["yaw"])]
    man = st.get("mannequin")
    if man:
        rows.append(("mannequin", f"{MODELS}/objects/mannequin/model.sdf", man["x"], man["y"], 0.0))
    for i, o in enumerate(st.get("objects") or []):
        rows.append((f"obj{i}_{o['class']}", f"{MODELS}/objects/{model_name(o['class'], o.get('color'))}/model.sdf",
                     o["x"], o["y"], math.radians(o.get("yaw_deg", 0))))
    out.mkdir(parents=True, exist_ok=True)
    (out / "start.json").write_text(json.dumps(start))
    (out / "spawn.tsv").write_text("".join(f"{n}\t{f}\t{x}\t{y}\t{yw}\n" for n, f, x, y, yw in rows))


def main(argv=None) -> int:
    a = argv or sys.argv[1:]
    suite = yaml.safe_load(open(a[0]))
    if a[1] == "--ids":
        print(" ".join(gazebo_ids(suite)))
        return 0
    case = [c for c in suite["cases"] if c["id"] == a[1]][0]
    setup(case, Path(a[2]))
    print(case["id"])
    return 0


if __name__ == "__main__":
    sys.exit(main())
