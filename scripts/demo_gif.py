#!/usr/bin/env python3
"""Top-down demo GIF REPLAYED FROM THE LOGS of one dev run (results/s5c/<run>): not a screen capture.

Background = the drone's own final occupancy map (explore.json maps mission_0.1); walls = world_spec floor plan;
drone = ground-truth track (explore.json trace); hexapod = route out (planned) + carry walk (walk_rows, odometry
ground truth); objects = start / end poses (hexapod.json). Usage: demo_gif.py RUN_DIR OUT.gif
Needs matplotlib + Pillow (present in the skyfetch/px4 image; run it there)."""
import json
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from skyfetch_core import world_spec as W  # noqa: E402


def walls(ax):
    for x0, x1, y0, y1 in W.ROOMS.values():
        ax.plot([x0, x1, x1, x0, x0], [y0, y0, y1, y1, y0], color="#333", lw=2.2, zorder=2)
    for axis, c, lo, hi in W.DOORS.values():           # doors drawn as gaps
        if axis == "x":
            ax.plot([c, c], [lo, hi], color="white", lw=4, zorder=3)
        else:
            ax.plot([lo, hi], [c, c], color="white", lw=4, zorder=3)


def main(run, out):
    e = json.load(open(os.path.join(run, "drone", "explore.json")))
    hp = os.path.join(run, "hexapod", "hexapod.json")
    h = json.load(open(hp)) if os.path.exists(hp) else None
    sc = (json.load(open(os.path.join(run, "chain_report.json"))) if os.path.exists(os.path.join(run, "chain_report.json")) else {})
    m = e["maps"]["mission_0.1"]
    g = np.array(m["cells"], float).reshape(m["h"], m["w"])
    img = np.where(g < 0, 0.75, np.where(g >= 50, 0.0, 1.0))
    ox, oy, res = m["origin"][0], m["origin"][1], m["res"]
    ext = [ox, ox + m["w"] * res, oy, oy + m["h"] * res]
    tr = [(r[0], r[1], r[5], r[6]) for r in e["trace"]]          # t, state, gt x, gt y
    frames = []

    def frame(title, k_drone, hex_pts=None, carry_k=None, obj_xy=None):
        fig, ax = plt.subplots(figsize=(4.6, 4.8), dpi=80)
        ax.imshow(img, origin="lower", extent=ext, cmap="gray", vmin=0, vmax=1, zorder=0)
        walls(ax)
        ax.add_patch(plt.Rectangle((W.PAD[0] - W.PAD_SIZE_M / 2, W.PAD[1] - W.PAD_SIZE_M / 2), W.PAD_SIZE_M, W.PAD_SIZE_M,
                                   fc="none", ec="tab:blue", lw=1.5, zorder=4))
        ax.add_patch(plt.Circle(W.HOME, W.HOME_RADIUS_M, fc="none", ec="tab:green", lw=1.5, zorder=4))
        xs = [p[2] for p in tr[:k_drone + 1]]
        ys = [p[3] for p in tr[:k_drone + 1]]
        ax.plot(xs, ys, color="tab:blue", lw=1.3, zorder=5)
        ax.plot(xs[-1:], ys[-1:], "o", color="tab:blue", ms=7, zorder=6)
        if hex_pts:
            ax.plot([p[0] for p in hex_pts], [p[1] for p in hex_pts], color="tab:green", lw=1.8, zorder=5)
            ax.plot([hex_pts[-1][0]], [hex_pts[-1][1]], "s", color="tab:green", ms=8, zorder=6)
        if obj_xy:
            ax.plot([obj_xy[0]], [obj_xy[1]], "*", color="tab:orange", ms=13, zorder=7)
        ax.set_xlim(-0.2, W.SIZE + 0.2)
        ax.set_ylim(-0.2, W.SIZE + 0.2)
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_title(title, fontsize=9)
        fig.text(0.5, 0.01, "replay from logs (dev run " + os.path.basename(run.rstrip("/")) + ")", ha="center", fontsize=6)
        fig.canvas.draw()
        frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[..., :3]))
        plt.close(fig)

    obj0 = None
    if h and h.get("objects_start"):
        obj0 = list(h["objects_start"].values())[0][:2]
    step = max(1, len(tr) // 45)
    for k in range(0, len(tr), step):
        frame(f"drone: {tr[k][1].lower()}  t={tr[k][0]:.0f} s", k, obj_xy=obj0)
    if h:
        c = h["chain"]
        out_pts = (c.get("routes", {}).get("out") or {}).get("pts") or []
        rows = h.get("walk_rows") or []
        frame("hexapod: walks out (drone landed)", len(tr) - 1, hex_pts=out_pts, obj_xy=obj0)
        frame("hexapod: wrist-camera servo + grasp", len(tr) - 1, hex_pts=out_pts, obj_xy=obj0)
        s2 = max(1, len(rows) // 25)
        for k in range(0, len(rows), s2):
            pts = out_pts + [[r["x"], r["y"]] for r in rows[:k + 1]]
            frame(f"hexapod: carries it home  t={rows[k]['t']:.0f} s", len(tr) - 1, hex_pts=pts,
                  obj_xy=[rows[k]["x"], rows[k]["y"]])
        fin = (h.get("target_final") or {}).get("xy")
        pts = out_pts + [[r["x"], r["y"]] for r in rows]
        res_ = sc.get("reported") or c.get("result")
        for _ in range(8):
            frame(f"result: {res_}", len(tr) - 1, hex_pts=pts, obj_xy=fin)
    frames[0].save(out, save_all=True, append_images=frames[1:], duration=160, loop=0, optimize=True)
    print(out, len(frames), "frames")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
