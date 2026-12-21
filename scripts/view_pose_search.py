"""S7 readiness: search a wrist view pose for a class (method of skyfetch_core.servo VIEW_Q: synthetic wrist frames,
the object at its top-down zone and 7 cm off in 8 directions; gurdy3 observe with our zone must find it, not cut by the
image border, estimate error <= ERR_MAX; joints LIMIT_MARGIN inside the limits; arm collision free).
Shapes = the Gazebo collision geometry of sim/models/objects (cone: 3 stacked cylinders + base plate; toolbox: body +
handle posts + bar). HOST ONLY (no physics). Usage: python scripts/view_pose_search.py CLASS [servo_rule]
servo_rule (mini_toolbox, 2026-12-21): the rule written in skyfetch_core/servo.py instead of the stricter full-view-at-7-cm
one (a 12 cm box 7 cm off is cut by the border at every pose): detected at 7 cm in 8 directions (a partial view is
allowed: the servo steps towards it), fully in view with error <= ERR_MAX at the zone and 2 cm off in 8 directions, and
fully in view at the zone turned 0..165 deg (the handle yaw needs the uncut top layer)."""
import itertools
import json
import math
import sys

import numpy as np

sys.path.insert(0, ".")
from skyfetch_core import grasp_topdown as T  # noqa: E402
from skyfetch_core import servo as S  # noqa: E402
from skyfetch_core import wrist_sim as WS  # noqa: E402

ERR_MAX = 0.01


def shapes(cls, x, y, gz):
    """Collision geometry in base_link (object yaw = robot yaw, as in the rig runs: the world object yaw 0 vs base)."""
    if cls == "mini_cone":
        return [{"box": (x - 0.04, x + 0.04, y - 0.04, y + 0.04, gz, gz + 0.008)},
                {"cyl": (x, y, 0.030, 0.039)}, {"cyl": (x, y, 0.0205, 0.070)}, {"cyl": (x, y, 0.0108, 0.100)}]
    if cls == "mini_toolbox":
        return [{"box": (x - 0.06, x + 0.06, y - 0.025, y + 0.025, gz, gz + 0.06)},
                {"box": (x - 0.04, x - 0.03, y - 0.01, y + 0.01, gz + 0.06, gz + 0.085)},
                {"box": (x + 0.03, x + 0.04, y - 0.01, y + 0.01, gz + 0.06, gz + 0.085)},
                {"box": (x - 0.04, x + 0.04, y - 0.01, y + 0.01, gz + 0.085, gz + 0.095)}]
    raise ValueError(cls)


def _shift(obs, gz):
    return obs


def evaluate_servo_rule(cls, q, a, robot, gz, rng):
    from skyfetch_core import toolbox_yaw as TY
    lo_hi = [a.limits[n] for n in T.A.ARM_JOINTS]
    if not all(lo + S.LIMIT_MARGIN <= v <= hi - S.LIMIT_MARGIN for v, (lo, hi) in zip(q, lo_hi)):
        return None
    if not T.A.collision_free(a, np.array(q), robot, gz, opening=0.08):
        return None
    Tm = T.A.T_base_wrist_optical(a, np.array(q))
    z = np.array(T.zone(cls))
    worst = 0.0
    for d, full in ((0.07, False), (0.02, True), (0.0, True)):
        for k in range(8 if d else 1):
            p = z + d * np.array([math.cos(2 * math.pi * k / 8), math.sin(2 * math.pi * k / 8)])
            dep = WS.render(Tm, shapes(cls, p[0], p[1], gz), gz, noise=0.002, rng=rng)
            o = S.observe(cls, dep, WS.intrinsics(), Tm, prior_xy=tuple(z))
            if not o.ok or o.xy is None or (full and o.partial):
                return None
            if full:
                worst = max(worst, float(np.hypot(*(np.array(o.xy) - p))))
                if worst > ERR_MAX:
                    return None
    for deg in range(0, 180, 15):                                 # turned toolbox at the zone: handle yaw readable
        y = math.radians(deg)
        sh = [dict(s, yaw=y, about=(z[0], z[1])) for s in shapes(cls, z[0], z[1], gz)]
        dep = WS.render(Tm, sh, gz, noise=0.002, rng=rng)
        dec = TY.decide(dep, WS.intrinsics(), Tm, cls, xy_hint=tuple(z))
        if not dec["ok"] or dec["yaw_est"]["partial"] or TY.circ_err(dec["yaw_est"]["yaw"], y, math.pi) > math.radians(3):
            return None
    return worst


def evaluate(cls, q, a, robot, gz, rng):
    if SERVO_RULE:
        return evaluate_servo_rule(cls, q, a, robot, gz, rng)
    lo_hi = [a.limits[n] for n in T.A.ARM_JOINTS]
    if not all(lo + S.LIMIT_MARGIN <= v <= hi - S.LIMIT_MARGIN for v, (lo, hi) in zip(q, lo_hi)):
        return None
    if not T.A.collision_free(a, np.array(q), robot, gz, opening=0.08):
        return None
    Tm = T.A.T_base_wrist_optical(a, np.array(q))
    z = np.array(T.zone(cls))
    worst = 0.0
    for k in range(9):
        p = z if k == 8 else z + 0.07 * np.array([math.cos(2 * math.pi * k / 8), math.sin(2 * math.pi * k / 8)])
        obs_ = []
        for sh in shapes(cls, p[0], p[1], gz):
            if "cyl" in sh:                                      # wrist_sim cylinders stand on the floor (z0 = gz)
                obs_.append(sh)
            else:
                obs_.append(sh)
        dep = WS.render(Tm, obs_, gz, noise=0.002, rng=rng)
        o = S.observe(cls, dep, WS.intrinsics(), Tm, prior_xy=tuple(z))
        if not o.ok or o.partial or o.xy is None:
            return None
        worst = max(worst, float(np.hypot(*(np.array(o.xy) - p))))
        if worst > ERR_MAX:
            return None
    return worst


SERVO_RULE = False


def main():
    global SERVO_RULE
    cls = sys.argv[1]
    SERVO_RULE = sys.argv[2:3] == ["servo_rule"]
    a, robot = T.load()
    gz = T.A.ground_z(robot)
    rng = np.random.default_rng(0)
    grid = {}
    sh = np.round(np.arange(1.6, 2.61, 0.05), 3)
    el = np.round(np.arange(-2.6, -1.59, 0.05), 3)
    wp = np.round(np.arange(-1.6, -0.79, 0.1), 3)
    for s_, e_, w_ in itertools.product(sh, el, wp):
        q = [0.0, float(s_), float(e_), float(w_), 0.0]
        r = evaluate(cls, q, a, robot, gz, rng)
        if r is not None:
            grid[(s_, e_, w_)] = r
    best = None
    for (s_, e_, w_), r in grid.items():                      # passing neighbours on every axis
        nb = [(round(s_ + d, 3), e_, w_) for d in (-0.05, 0.05)] + [(s_, round(e_ + d, 3), w_) for d in (-0.05, 0.05)] \
            + [(s_, e_, round(w_ + d, 3)) for d in (-0.1, 0.1)]
        if all(n in grid for n in nb):
            score = max([r] + [grid[n] for n in nb])
            if best is None or score < best[1]:
                best = ((s_, e_, w_), score, r)
    if best is None and grid:                                  # no pose with every neighbour passing: most passing
        def nbs(k):
            s_, e_, w_ = k
            return [(round(s_ + d, 3), e_, w_) for d in (-0.05, 0.05)] + [(s_, round(e_ + d, 3), w_) for d in (-0.05, 0.05)] \
                + [(s_, e_, round(w_ + d, 3)) for d in (-0.1, 0.1)]
        k = max(grid, key=lambda k: (sum(n in grid for n in nbs(k)), -grid[k]))
        best = (k, grid[k], grid[k])
        print("no pose with all 6 neighbours passing; most:", sum(n in grid for n in nbs(k)), file=sys.stderr)
    print(json.dumps({"class": cls, "all_passing": {f"{k[0]},{k[1]},{k[2]}": round(v, 4) for k, v in grid.items()}}),
          file=sys.stderr)
    print(json.dumps({"class": cls, "passing": len(grid), "best": None if best is None else
                      {"q": [0.0, best[0][0], best[0][1], best[0][2], 0.0], "max_err_m": round(best[2], 4),
                       "max_err_with_neighbours_m": round(best[1], 4)}}))


if __name__ == "__main__":
    main()
