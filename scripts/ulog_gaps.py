"""Max gap of PX4's received offboard stream (offboard_control_mode, trajectory_setpoint) in a flight log.
User 2026-12-21: report the max setpoint gap per run. Runs in the container (pyulog): python3 scripts/ulog_gaps.py <ulg>"""
import json
import sys

import numpy as np
from pyulog import ULog

u = ULog(sys.argv[1], ["offboard_control_mode", "trajectory_setpoint", "vehicle_status"])
D = {d.name: d.data for d in u.data_list if d.multi_id == 0}
out = {}
for name in ("offboard_control_mode", "trajectory_setpoint"):
    ts = D[name]["timestamp"] / 1e6
    g = np.diff(ts)
    i = int(g.argmax()) if len(g) else 0
    out[name] = {"n": int(len(ts)), "max_gap_s": round(float(g[i]), 3) if len(g) else None,
                 "max_gap_at_s": round(float(ts[i]), 2) if len(g) else None, "gaps_over_0.3": int((g > 0.3).sum())}
S = D["vehicle_status"]
out["nav_states"] = [[round(float(t) / 1e6, 2), int(n), int(f)] for k, (t, n, f) in
                     enumerate(zip(S["timestamp"], S["nav_state"], S["failsafe"]))
                     if k == 0 or (n, f) != (S["nav_state"][k - 1], S["failsafe"][k - 1])]
print(json.dumps(out))
