"""Quiet held-out output (user 2026-12-22, HELDOUT=true): one line per run with ONLY the id, the run number, PASS/FAIL,
outcome codes and scored metrics. Never a coordinate, class, colour or free-text reason (those can describe the
scenario). Everything else stays in the run's files, read only after all 3 runs (then the suite is a regression suite)."""
from __future__ import annotations

import json
import re
import sys

CODE = re.compile(r"^[A-Z][A-Z_]*$")
REASON_CODES = {"reported": "OUTCOME", "home zone": "NOT_HOME", "not landed": "DRONE_NOT_HOME", "safety": "SAFETY",
                "false": "FALSE_CLAIM", "time": "TIME", "moved": "OBJECT_MOVED", "picked": "PICKED"}


def _num(v, nd=3):
    return None if v is None else round(float(v), nd)


def _reason_codes(reasons) -> list[str]:
    out = []
    for r in reasons or []:
        r = str(r).lower()
        out.append(next((c for k, c in REASON_CODES.items() if k in r), "OTHER"))
    return sorted(set(out))


def _code(v) -> str | None:
    return v if isinstance(v, str) and CODE.match(v) else (None if v is None else "OTHER")


def mission_line(sid: str, run: int, rep: dict) -> str:
    d = rep.get("drone") or {}
    h = rep.get("hexapod") or {}
    never = sorted(((d.get("safety_stop") or {}).get("events") or {}).keys())
    m = {"est_err_m": _num((d.get("target") or {}).get("error_m")), "pad_err_m": _num(d.get("landing_err_m")),
         "touchdown_mps": _num(d.get("touchdown_mps")), "contacts": d.get("contacts"),
         "drone_sim_s": _num(d.get("sim_s"), 1), "sim_total_s": _num(rep.get("sim_total_s"), 1),
         "wsl_peak_mb": (d.get("ram") or {}).get("wsl_used_peak_mb"),
         "false_detections": (d.get("detections") or {}).get("false")}
    parts = [f"{sid}", f"run{run}", "PASS" if rep.get("pass") else "FAIL", f"reported={_code(rep.get('reported'))}",
             f"drone={_code(d.get('result'))}", f"hexapod={_code(h.get('result') if isinstance(h, dict) else None)}",
             f"false_claim={bool(rep.get('false_claim'))}", f"never={','.join(never) or '-'}",
             f"reasons={','.join(_reason_codes(rep.get('reasons'))) or '-'}"]
    parts += [f"{k}={v}" for k, v in m.items()]
    return " ".join(parts)


def main(argv=None) -> int:
    a = argv or sys.argv[1:]
    sid, run, path = a[0], int(a[1]), a[2]
    try:
        rep = json.load(open(path))
    except Exception:                                   # noqa: BLE001 - no detail: it could quote the scenario
        print(f"{sid} run{run} FAIL reported=NO_REPORT")
        return 1
    print(mission_line(sid, run, rep))
    return 0


if __name__ == "__main__":
    sys.exit(main())
