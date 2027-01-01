#!/usr/bin/env python3
"""Early check (user 2027-01-01): real-time factors measured in the box smoke test -> projected wall time of ONE full d1
film try. RTF from the film frames themselves: file name = sim time, file mtime = wall time (frames written at 15 Hz
sim). Prints JSON; the laptop (box.py) adds the time already used + 2 tries + edit + final copy and decides.
   project.py SMOKE_DRONE_DIR PROBE_HEXAPOD_DIR"""
import json
import sys
from pathlib import Path

HEX_SIM_S = 95.5 * 1.3          # d1 hexapod phase sim time on the laptop (results/s5c/d1_can_20261223T061720) + 30 %
DRONE_SIM_S = 120.0 * 1.3       # d1 drone phase sim time until landed + the 60 s rest, + 30 %
SKIP_S = 20.0                   # wall seconds after the first frame not used (start-up transients)


def rtf(film: Path):
    fs = sorted(film.glob("*.jpg"), key=lambda p: float(p.stem))
    rows = [(float(p.stem), p.stat().st_mtime) for p in fs]
    if len(rows) < 30:
        return None, len(rows)
    w0 = rows[0][1] + SKIP_S
    rows = [r for r in rows if r[1] >= w0] or rows
    (s0, w0), (s1, w1) = rows[0], rows[-1]
    return (round((s1 - s0) / (w1 - w0), 3) if w1 > w0 else None), len(fs)


def first_frame_after_start(d: Path):
    """wall seconds from the phase's first log file to its first film frame (= start-up overhead)."""
    fs = sorted(d.glob("film/*.jpg"), key=lambda p: p.stat().st_mtime)
    logs = [p.stat().st_mtime for p in d.glob("*.log")] + [p.stat().st_mtime for p in d.glob("*.txt")]
    if not fs or not logs:
        return None
    return round(fs[0].stat().st_mtime - min(logs), 1)


def main():
    dd, hd = Path(sys.argv[1]), Path(sys.argv[2])
    r_d, n_d = rtf(dd / "film")
    r_h, n_h = rtf(hd / "film")
    o = {"drone_rtf": r_d, "drone_frames": n_d, "hexapod_rtf": r_h, "hexapod_frames": n_h,
         "drone_startup_s": first_frame_after_start(dd), "hexapod_startup_s": first_frame_after_start(hd)}
    if r_d and r_h:
        o["try_wall_s"] = round((o["drone_startup_s"] or 180) + DRONE_SIM_S / r_d + 60
                                + (o["hexapod_startup_s"] or 180) + HEX_SIM_S / r_h + 60)
    print(json.dumps(o))


if __name__ == "__main__":
    main()
