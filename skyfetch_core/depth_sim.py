"""Depth images for tests and the mock (S4 low-obstacle layer; user 2026-12-21). numpy only, MOCK, not physics.

render(cam, body_pos, yaw, boxes, tilt) -> HxW float32 optical-axis depth (inf = nothing within range), like the Gazebo
RGB-D camera (clip 0.1-4.0 m): floor plane z = 0 plus axis-aligned boxes (x0, x1, y0, y1, z0, z1). `tilt` = extra
(roll, pitch) of the drone body in rad (a moving multicopter leans), applied to the camera on top of its mount pitch.
"""
from __future__ import annotations

import math

import numpy as np

from skyfetch_core import world_spec as W

CHAIR_PARTS = [((0.42, 0.42, 0.04), (0, 0, 0.45)), ((0.04, 0.42, 0.45), (-0.19, 0, 0.70))] + \
    [((0.04, 0.04, 0.43), (sx, sy, 0.215)) for sx in (-0.19, 0.19) for sy in (-0.19, 0.19)]   # sim/models/objects/chair_brown
LARGE_SIZE = {"box": (0.40, 0.40, 0.35), "barrel": (0.55, 0.55, 0.90), "fire_extinguisher": (0.16, 0.16, 0.50),
              "traffic_cone": (0.30, 0.30, 0.70), "toolbox": (0.45, 0.20, 0.20), "mannequin": (0.45, 0.25, 1.70)}
SMALL_SIZE = {"can": (0.066, 0.066, 0.12), "small_box": (0.05, 0.05, 0.05), "mini_cone": (0.08, 0.08, 0.10),
              "mini_extinguisher": (0.05, 0.05, 0.12), "mini_toolbox": (0.12, 0.07, 0.08)}


def wall_boxes() -> list:
    out = [(x0, x1, y0, y1, 0.0, W.CEILING_M) for x0, x1, y0, y1 in W.wall_rects()]
    h = W.WALL_T / 2
    for axis, c, lo, hi in W.DOORS.values():                       # lintels over the 2.0 m doors
        out.append((c - h, c + h, lo, hi, 2.0, W.CEILING_M) if axis == "x" else (lo, hi, c - h, c + h, 2.0, W.CEILING_M))
    return out


def object_boxes(o: dict) -> list:
    """Boxes of one scenario object {class, x, y[, yaw_deg]} (yaw ignored: axis-aligned approximation)."""
    x, y, c = o["x"], o["y"], o["class"]
    if c == "chair":
        return [(x + px - sx / 2, x + px + sx / 2, y + py - sy / 2, y + py + sy / 2, pz - sz / 2, pz + sz / 2)
                for (sx, sy, sz), (px, py, pz) in CHAIR_PARTS]
    sx, sy, sz = LARGE_SIZE.get(c) or SMALL_SIZE.get(c) or (0.1, 0.1, 0.1)
    return [(x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2, 0.0, sz)]


def _rot_tilt(roll: float, pitch: float):
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return ry @ rx


def camera_frame(cam, body_pos, yaw, tilt=(0.0, 0.0)):
    """(camera position in the map, R_map_optical) with the body tilt (roll, pitch in the body frame)."""
    c, s = math.cos(yaw), math.sin(yaw)
    r_yaw = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    r_tilt = _rot_tilt(*tilt)
    r_b_o = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
    p = cam.pitch_down
    r_pitch = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    R = r_yaw @ r_tilt @ r_pitch @ r_b_o
    pos = np.array(body_pos, float) + r_yaw @ r_tilt @ np.array(cam.mount, float)
    return pos, R


def render(cam, body_pos, yaw, boxes, tilt=(0.0, 0.0), near: float = 0.1, far: float = 4.0, stride: int = 1) -> np.ndarray:
    """stride > 1: only every stride-th pixel is rendered (the others stay inf) - the mock's cheap camera."""
    pos, R = camera_frame(cam, body_pos, yaw, tilt)
    f = cam.fx
    vs, us = np.mgrid[0:cam.height:stride, 0:cam.width:stride]
    d_opt = np.stack([(us + 0.5 - cam.width / 2) / f, (vs + 0.5 - cam.height / 2) / f, np.ones(us.shape)], -1)
    d = d_opt.reshape(-1, 3) @ R.T                                 # map direction per pixel (optical z = 1)
    t = np.full(len(d), np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        tf = -pos[2] / d[:, 2]
        t = np.where((d[:, 2] < 0) & (tf > 0), tf, t)
        if boxes:
            B = np.asarray(boxes, float)                           # (M, 6)
            lo, hi = B[:, [0, 2, 4]], B[:, [1, 3, 5]]
            inv = 1.0 / d                                          # (N, 3)
            t1 = (lo[None, :, :] - pos[None, None, :]) * inv[:, None, :]
            t2 = (hi[None, :, :] - pos[None, None, :]) * inv[:, None, :]
            tmin = np.nanmax(np.minimum(t1, t2), axis=2)
            tmax = np.nanmin(np.maximum(t1, t2), axis=2)
            hit = (tmax >= np.maximum(tmin, 0)) & (tmax > 0)
            tb = np.where(hit, np.where(tmin > 0, tmin, np.inf), np.inf).min(axis=1)
            t = np.minimum(t, tb)
    t = np.where((t >= near) & (t <= far), t, np.inf)
    if stride == 1:
        return t.reshape(cam.height, cam.width).astype(np.float32)
    out = np.full((cam.height, cam.width), np.inf, np.float32)
    out[0:cam.height:stride, 0:cam.width:stride] = t.reshape(us.shape)
    return out
