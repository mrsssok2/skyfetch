"""Synthetic wrist RGB-D depth frames for host tests of the visual servo (S5b; MOCK, not physics). numpy only.

render(T_base_opt, objects, ground_z) -> HxW float32 depth (optical z, m; inf = nothing within the clip), like the
gurdy wrist camera (arm.yaml wrist_camera: 320x240, hfov 1.2, clip 0.07-1.0 m): floor plane z = ground_z in base_link,
plus vertical cylinders {"cyl": (x, y, radius, height)} and boxes {"box": (x0, x1, y0, y1, z0, z1)} in base_link
(optional "yaw" + "about": (x, y): the box turned by yaw about that vertical axis).
"""
from __future__ import annotations

import math

import numpy as np

W_, H_, HFOV, NEAR, FAR = 320, 240, 1.2, 0.07, 1.0


def intrinsics(width=W_, height=H_, hfov=HFOV):
    f = (width / 2) / math.tan(hfov / 2)
    return (f, f, width / 2, height / 2)


def render(T_base_opt, objects, ground_z: float, width=W_, height=H_, hfov=HFOV, near=NEAR, far=FAR, noise=0.0, rng=None):
    fx, fy, cx, cy = intrinsics(width, height, hfov)
    vs, us = np.mgrid[0:height, 0:width]
    d_opt = np.stack([(us + 0.5 - cx) / fx, (vs + 0.5 - cy) / fy, np.ones(us.shape)], -1).reshape(-1, 3)
    R, o = np.asarray(T_base_opt)[:3, :3], np.asarray(T_base_opt)[:3, 3]
    d = d_opt @ R.T                                         # base direction per pixel; optical z component = 1
    t = np.full(len(d), np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        tf = (ground_z - o[2]) / d[:, 2]
        t = np.where((d[:, 2] < 0) & (tf > 0), tf, t)
        for ob in objects:
            if "cyl" in ob:
                x, y, r, h = ob["cyl"]
                z0, z1 = ground_z, ground_z + h
                px, py = o[0] - x, o[1] - y
                a = d[:, 0] ** 2 + d[:, 1] ** 2
                b = 2 * (px * d[:, 0] + py * d[:, 1])
                c = px * px + py * py - r * r
                disc = b * b - 4 * a * c
                ts = (-b - np.sqrt(np.maximum(disc, 0))) / (2 * a)
                zs = o[2] + ts * d[:, 2]
                side = (disc >= 0) & (ts > 0) & (zs >= z0) & (zs <= z1)
                t = np.where(side & (ts < t), ts, t)
                tc = (z1 - o[2]) / d[:, 2]                  # top cap
                xc, yc = o[0] + tc * d[:, 0] - x, o[1] + tc * d[:, 1] - y
                cap = (tc > 0) & (xc * xc + yc * yc <= r * r)
                t = np.where(cap & (tc < t), tc, t)
            else:
                x0, x1, y0, y1, z0, z1 = ob["box"]
                lo, hi = np.array([x0, y0, z0]), np.array([x1, y1, z1])
                ob_o, ob_d = o, d
                if ob.get("yaw"):                       # rays into the box frame: rotate by -yaw about `about`
                    ax, ay = ob["about"]
                    c, s = math.cos(-ob["yaw"]), math.sin(-ob["yaw"])
                    Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
                    piv = np.array([ax, ay, 0.0])
                    ob_o = Rz @ (o - piv) + piv
                    ob_d = d @ Rz.T
                inv = 1.0 / ob_d
                t1, t2 = (lo - ob_o) * inv, (hi - ob_o) * inv
                tmin = np.nanmax(np.minimum(t1, t2), axis=1)
                tmax = np.nanmin(np.maximum(t1, t2), axis=1)
                hit = (tmax >= np.maximum(tmin, 0)) & (tmin > 0)
                t = np.where(hit & (tmin < t), tmin, t)
    if noise > 0:
        rng = rng or np.random.default_rng(0)
        t = t + rng.normal(0, noise, t.shape)
    t = np.where((t >= near) & (t <= far), t, np.inf)
    return t.reshape(height, width).astype(np.float32)
