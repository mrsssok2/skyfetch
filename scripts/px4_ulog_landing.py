#!/usr/bin/env python3
"""Land-detector timeline from a PX4 ulog (explore run 1: a floor landing was not detected; cause open).

usage (pyulog is in skyfetch/px4:jazzy-v1.17.0, not on the host):
  docker run --rm --entrypoint python3 -v $PWD:/w -w /w skyfetch/px4:jazzy-v1.17.0 \
      scripts/px4_ulog_landing.py results/s3/<run>/ulog/<date>/<file>.ulg [--every 0.5]
Prints, from the last AUTO_LAND (nav_state 18) on, every --every seconds: thrust setpoint, hover-thrust estimate
(+ valid), the low-throttle threshold PX4 computes from them, and the land detector's flags.
"""
import argparse
import bisect

from pyulog import ULog

TOPICS = ["vehicle_land_detected", "vehicle_thrust_setpoint", "hover_thrust_estimate", "vehicle_status",
          "vehicle_local_position", "actuator_motors", "vehicle_torque_setpoint"]


def series(ulog, name):
    for d in ulog.data_list:
        if d.name == name and d.multi_id == 0:
            return d.data
    return None


def at(data, t_us, field):
    if data is None or field not in data:
        return None
    ts = data["timestamp"]
    i = bisect.bisect_right(ts, t_us) - 1
    return None if i < 0 else data[field][i]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ulg")
    ap.add_argument("--every", type=float, default=0.5)
    ap.add_argument("--thr-min", type=float, default=None, help="MPC_THR_MIN (default: from the log's params)")
    a = ap.parse_args()
    u = ULog(a.ulg, TOPICS)
    p = u.initial_parameters
    thr_min = a.thr_min if a.thr_min is not None else p.get("MPC_THR_MIN")
    thr_hover = p.get("MPC_THR_HOVER")
    print(f"params: MPC_THR_MIN={thr_min} MPC_THR_HOVER={thr_hover} MPC_USE_HTE={p.get('MPC_USE_HTE')} "
          f"LNDMC_Z_VEL_MAX={p.get('LNDMC_Z_VEL_MAX')} LNDMC_TRIG_TIME={p.get('LNDMC_TRIG_TIME')}")
    for ch in u.changed_parameters:
        if ch[1] in ("MPC_THR_MIN", "MPC_THR_HOVER", "MPC_USE_HTE"):
            print("param change", ch)
    S = {n: series(u, n) for n in TOPICS}
    st = S["vehicle_status"]
    land_t = None
    for i, ns in enumerate(st["nav_state"]):
        if ns == 18 and (i == 0 or st["nav_state"][i - 1] != 18):
            land_t = st["timestamp"][i]
    if land_t is None:
        print("no AUTO_LAND in this log")
        return
    end = st["timestamp"][-1]
    print(f"AUTO_LAND from {land_t / 1e6:.2f} s to log end {end / 1e6:.2f} s")
    print("t_s     z      vz     thrust  hover  hvalid  low_thr_thr  low_thr gnd_c maybe landed in_desc vert horiz rot  motors")
    t = land_t
    L, T, H, P, M = S["vehicle_land_detected"], S["vehicle_thrust_setpoint"], S["hover_thrust_estimate"], \
        S["vehicle_local_position"], S["actuator_motors"]
    while t <= end:
        thr = at(T, t, "xyz[2]")
        thr = -thr if thr is not None else None
        hv, hval = at(H, t, "hover_thrust"), at(H, t, "valid")
        hover = hv if (hval and hv == hv) else thr_hover
        k = 0.6 if hval else 0.3
        low = thr_min + (hover - thr_min) * k if (thr_min is not None and hover is not None) else None
        mot = [at(M, t, f"control[{i}]") for i in range(4)] if M is not None else []
        f = lambda n: int(bool(at(L, t, n)))
        print(f"{t / 1e6:7.2f} {at(P, t, 'z') or 0:6.3f} {at(P, t, 'vz') or 0:6.3f} {thr if thr is not None else float('nan'):6.3f} "
              f"{hv if hv is not None else float('nan'):6.3f} {int(bool(hval))}      {low if low is not None else float('nan'):6.3f}      "
              f"{f('has_low_throttle')}       {f('ground_contact')}     {f('maybe_landed')}     {f('landed')}      "
              f"{f('in_descend')}       {f('vertical_movement')}    {f('horizontal_movement')}     {f('rotational_movement')}   "
              f"{[round(m, 2) if m is not None else None for m in mot]}")
        t += int(a.every * 1e6)


if __name__ == "__main__":
    main()
