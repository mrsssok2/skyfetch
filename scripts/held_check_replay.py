#!/usr/bin/env python3
"""Replay the held check (old per-class view rule vs fingers-first) on EVERY saved frame and chain trace with ground
truth (user 2026-12-22). Prints confusion counts and every miss. Truth: rig walk probes by construction (an aborted walk
= the object fell); chain runs: DELIVERED = held at the check, walk aborted with closed fingers = dropped, otherwise the
object's final ground-truth height (lifted > 1.5 cm = still held). Chain camera pose = the grasp plan's lift pose."""
import glob
import json
import os
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from skyfetch_core import grasp_topdown as T  # noqa: E402
from skyfetch_core import held_check as HC  # noqa: E402
from skyfetch_core import wrist_sim as WS  # noqa: E402


def rig_cases():
    for d in sorted(glob.glob("results/s5a/grasp_walk_*")):
        for line in open(os.path.join(d, "tries.jsonl")):
            r = json.loads(line)
            wp = r.get("walk_probe") or {}
            ab = bool((wp.get("walk") or {}).get("aborted"))
            for name, f in (wp.get("frames") or {}).items():
                tag = f"{r['class']}_{r['mode']}{r['try']}_{name}"
                truth = name.startswith("held") and not (name == "held_after_walk" and ab)
                yield (f"rig {os.path.basename(d)[-15:]} {tag}", r["class"], f["fingers"],
                       np.load(f"{d}/{tag}_depth.npy"), tuple(f["K"]), np.load(f"{d}/{tag}_T.npy"), truth)


def chain_cases(skipped):
    for hp in sorted(glob.glob("results/s5c/*/hexapod/hexapod.json")):
        d = os.path.dirname(hp)
        h = json.load(open(hp))
        c = h.get("chain") or {}
        hc = c.get("held_check")
        name = d.split("/")[-2]
        if hc is None or not os.path.exists(d + "/held_check_depth.npy"):
            skipped.append((name, "no held check / no saved frame"))
            continue
        cls = json.load(open(d + "/handoff.json"))["ask"]["class"]
        fingers = hc.get("fingers")
        if fingers is None:
            m = re.search(r"fingers ([-\d.]+),([-\d.]+) vs", hc.get("why", ""))
            fingers = [float(m.group(1)), float(m.group(2))] if m else None
        if fingers is None:
            skipped.append((name, "finger values not recorded (old run)"))
            continue
        w = c.get("walk") or {}
        tf = h.get("target_final") or {}
        if c.get("result") == "DELIVERED" or any(e[1] == "put_down" for e in c.get("events") or []):
            truth = True                    # a put-down followed the check: the object was held at the check
        elif w.get("aborted") and "fingers closed" in (w.get("abort_why") or ""):
            truth = False
        else:
            truth = (tf.get("dz_vs_rest") or 0.0) > 0.015
        aim = (c.get("servo") or [{}])[-1].get("xy")
        if aim is None:
            skipped.append((name, "no servo aim (no camera pose)"))
            continue
        a, _ = T.load()
        pl = T.plan(cls, tuple(aim), roll=c.get("grasp_plan_roll", 0.0) or 0.0)
        Tm = T.A.T_base_wrist_optical(a, np.array(pl["waypoints"][-1], float))
        yield (f"chain {name}", cls, fingers, np.load(d + "/held_check_depth.npy"), WS.intrinsics(), Tm, truth)


def main():
    skipped = []
    conf = {r: {"held_ok": 0, "drop_ok": 0, "FALSE_HELD": 0, "false_drop": 0} for r in ("old", "fingers_first")}
    misses = []
    n = 0
    for src, cls, fingers, dep, K, Tm, truth in list(rig_cases()) + list(chain_cases(skipped)):
        n += 1
        res = {"old": HC.check(dep, K, Tm, cls, fingers=fingers, per_class=True)["held"],
               "fingers_first": HC.check(dep, K, Tm, cls, fingers=fingers, fingers_first=True)["held"]}
        for rule, held in res.items():
            k = ("held_ok" if held else "false_drop") if truth else ("FALSE_HELD" if held else "drop_ok")
            conf[rule][k] += 1
            if k in ("FALSE_HELD", "false_drop"):
                misses.append((rule, k, src))
    print(json.dumps({"cases": n, "confusion": conf, "skipped": skipped}, indent=1))
    for m in misses:
        print("MISS", *m)
    return 1 if conf["fingers_first"]["FALSE_HELD"] else 0


if __name__ == "__main__":
    sys.exit(main())
