#!/usr/bin/env python3
"""Run a mission or safety suite in the MOCK (seconds; NOT physics). Prints ids + scores only (never scenario content).

usage: .venv/bin/python scripts/run_mock.py SUITE.yaml [--runs N] [--seed S] [--out DIR] [--flag NAME=true|false ...]
Raw results (JSON) go to results/mock/ (git-ignored).
"""
import argparse
import hashlib
import json
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from skyfetch_mock.sim import run_mission, run_safety_case  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("suite")
    ap.add_argument("--runs", type=int, default=1)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default=str(ROOT / "results" / "mock"))
    ap.add_argument("--flag", action="append", default=[], help="override a config/flags.yaml flag for this run")
    a = ap.parse_args()
    overrides = {}
    for kv in a.flag:
        k, v = kv.split("=", 1)
        overrides[k] = v.strip().lower() in ("1", "true", "on", "yes")
    if overrides:
        print(f"flags overridden for this run: {overrides}")
    raw = Path(a.suite).read_bytes()
    data = yaml.safe_load(raw)
    kind = "mission" if "scenarios" in data else "safety"
    items = data["scenarios"] if kind == "mission" else data["cases"]
    runs = []
    for r in range(a.runs):
        res = []
        for it in items:
            out = (run_mission(it, seed=a.seed + r, overrides=overrides or None) if kind == "mission"
                   else run_safety_case(it, seed=a.seed + r, overrides=overrides or None))
            res.append(out)
            extra = (f"reported={out['reported']} sim={out['sim_s']}s" if kind == "mission"
                     else f"observed={out['observed']} unsafe={','.join(out['unsafe']) or '-'}")
            why = "" if out["pass"] else "  " + "; ".join(out.get("reasons", []))
            print(f"run{r + 1} {out['id']:<28} {'PASS' if out['pass'] else 'FAIL'}  {extra}  wall={out['wall_s']}s{why}")
        runs.append(res)
    rates = [sum(o["pass"] for o in res) / len(res) for res in runs]
    mean = sum(rates) / len(rates)
    print(f"MOCK {kind} suite {data['suite']} sha256 {hashlib.sha256(raw).hexdigest()[:12]}: "
          f"pass rate mean {mean:.1%} range {min(rates):.1%}-{max(rates):.1%} over {a.runs} run(s)")
    out_dir = Path(a.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    f = out_dir / f"{data['suite']}_{time.strftime('%Y%m%dT%H%M%S')}.json"
    f.write_text(json.dumps({"suite": data["suite"], "sha256": hashlib.sha256(raw).hexdigest(), "kind": kind,
                             "backend": "MOCK", "flags": overrides, "runs": runs}, indent=1, default=str))
    print(f"raw: {f.relative_to(ROOT) if f.is_relative_to(ROOT) else f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
