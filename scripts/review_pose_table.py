"""Re-view pose table for the toolbox handle yaw (user 2026-12-21, decision 1; host only).
For every arm pose (base yaw j0 too) within the joint limits (LIMIT_MARGIN), collision free and looking down (optical
axis z <= -0.5): where its optical axis meets the handle-top plane (floor + 0.09 m) and the camera height. Saved to
config/review_poses.json; toolbox_yaw.review_q(cls, xy) picks the HIGHEST pose that aims within AIM_TOL of the object
measured by the servo (higher = the whole 12 cm toolbox fits the 320x240 image more often).
Usage: python scripts/review_pose_table.py mini_toolbox"""
import itertools
import json
import sys

import numpy as np

from skyfetch_core import REPO_ROOT
from skyfetch_core import grasp_topdown as T
from skyfetch_core import servo as S

TOP_H = {"mini_toolbox": 0.09}
REACH = 0.07          # m: keep poses aiming within this of the zone (servo leaves the object <= tol_arm 0.04 off)


def main():
    cls = sys.argv[1]
    a, robot = T.load()
    gz = T.A.ground_z(robot)
    z = np.array(T.zone(cls))
    lims = [a.limits[n] for n in T.A.ARM_JOINTS]
    rows = []
    for j0, s_, e_, w_ in itertools.product(np.arange(-0.3, 0.301, 0.05), np.arange(1.5, 2.61, 0.05),
                                           np.arange(-2.6, -1.49, 0.05), np.arange(-1.6, -0.79, 0.1)):
        q = np.array([j0, s_, e_, w_, 0.0])
        if not all(lo + S.LIMIT_MARGIN <= v <= hi - S.LIMIT_MARGIN for v, (lo, hi) in zip(q, lims)):
            continue
        Tm = T.A.T_base_wrist_optical(a, q)
        p, ax = Tm[:3, 3], Tm[:3, 2]
        if ax[2] > -0.5:
            continue
        hit = p + (gz + TOP_H[cls] - p[2]) / ax[2] * ax
        if np.hypot(*(hit[:2] - z)) > REACH:
            continue
        if not T.A.collision_free(a, q, robot, gz, opening=0.08):
            continue
        rows.append({"q": [round(float(v), 3) for v in q], "aim": [round(float(hit[0]), 4), round(float(hit[1]), 4)],
                     "cam_h": round(float(p[2] - gz), 4), "down": round(float(-ax[2]), 3)})
    path = REPO_ROOT / "config" / "review_poses.json"
    allp = json.loads(path.read_text()) if path.exists() else {}
    allp[cls] = {"top_h": TOP_H[cls], "reach_m": REACH, "poses": rows}
    path.write_text(json.dumps(allp, indent=0))
    print(json.dumps({"class": cls, "poses": len(rows)}))


if __name__ == "__main__":
    main()
