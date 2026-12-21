#!/usr/bin/env python3
"""IMU continuity in a PX4 ulog (results 5.16-5.17): gaps in sensor_combined (4 ms nominal) and EKF2 time_slip growth,
in flight = from arming to the first AUTO_LAND, plus the final descent (AUTO_LAND while airborne).
Needs pyulog (not in requirements: PYULOG_PATH=<dir> or installed).
  python3 scripts/ulog_imu_gaps.py RUN_DIR [RUN_DIR ...]      (RUN_DIR holds ulog/*/*.ulg) -> one JSON line per run"""
import glob
import json
import os
import sys

import numpy as np

if os.environ.get("PYULOG_PATH"):
    sys.path.insert(0, os.environ["PYULOG_PATH"])
from pyulog import ULog  # noqa: E402

NAV_AUTO_LAND, ARMED = 18, 2


def gaps(run_dir: str) -> dict:
    u = ULog(sorted(glob.glob(os.path.join(run_dir, "ulog", "*", "*.ulg")))[-1],
             ["vehicle_status", "sensor_combined", "estimator_status", "vehicle_land_detected"])
    g = lambda n: [x for x in u.data_list if x.name == n and x.multi_id == 0][0].data   # noqa: E731
    st = g("vehicle_status")
    navs = list(zip(st["timestamp"] / 1e6, st["nav_state"], st["arming_state"]))
    t_arm = next(t for t, _, a in navs if a == ARMED)
    land = [t for t, n, _ in navs if n == NAV_AUTO_LAND]
    t_land = land[0] if land else navs[-1][0]
    ld = g("vehicle_land_detected")
    landed_t = [t / 1e6 for t, v in zip(ld["timestamp"], ld["landed"]) if v and t / 1e6 > t_land]
    t_down = landed_t[0] if landed_t else t_land
    ts = g("sensor_combined")["timestamp"] / 1e6
    es = g("estimator_status")
    te, slip = es["timestamp"] / 1e6, es["time_slip"]

    def window(a, b):
        m = (ts > a) & (ts < b)
        dt = np.diff(ts[m])
        mins = max(b - a, 1e-9) / 60
        me = (te > a) & (te < b)
        sg = float((slip[me][-1] - slip[me][0]) * 1e3) if me.sum() > 1 else None
        return {"minutes": round(mins, 2), "gaps_gt12ms": int((dt > 0.012).sum()), "gaps_gt20ms": int((dt > 0.02).sum()),
                "gaps_gt12ms_per_min": round(float((dt > 0.012).sum()) / mins, 1),
                "gaps_gt20ms_per_min": round(float((dt > 0.02).sum()) / mins, 1),
                "max_gap_ms": round(float(dt.max()) * 1e3, 1) if len(dt) else None,
                "time_slip_growth_ms": None if sg is None else round(sg, 1),
                "time_slip_growth_ms_per_min": None if sg is None else round(sg / mins, 1)}
    return {"run": run_dir, "flight": window(t_arm, t_land), "descent": window(t_land, t_down)}


if __name__ == "__main__":
    for d in sys.argv[1:]:
        print(json.dumps(gaps(d)))
