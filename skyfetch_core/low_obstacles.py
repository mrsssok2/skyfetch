"""Low obstacles for the DRONE from its depth camera (flag low_obstacle_layer; user 2026-12-21, S4 gate decision 2).

The 2D lidar maps only its plane (~1.15 m at 1.0 m flight); anything lower (the 0.925 m chair, a barrel, a box) is
invisible to the planner. This layer marks every depth point between the floor and the lidar plane in the planning map:

    depth (optical z) --intrinsics--> optical points --R_map_optical(yaw)--> points relative to the camera
      -> RANSAC floor plane (the drone leans a few degrees when it accelerates; the pose has only yaw)
      -> tilt correction (rotate the fitted floor normal to +z) -> height above the floor
      -> obstacle points: min_h <= height <= lidar plane -> 0.1 m cells (count of frames that saw them, max height)
    A cell blocks planning after `low_obstacle_min_hits` frames; it is cleared when it is in view, nothing was seen in
    it this frame and the camera sees THROUGH it (measured depth clearly farther at its pixel).

depth_to_points and fit_floor are copied from gurdy3 gurdy_core/gurdy_core/low_obstacles.py @ 10c0ea8
(docs/provenance.md); the rest (map frame, tilt correction, persistent cells) is new for the drone. numpy only.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from skyfetch_core import grid as G


@dataclass
class LowObstacleParams:
    stride: int = 4                  # pixel step (320 x 240 -> 80 x 60 points)
    min_range: float = 0.15
    max_range: float = 3.5           # camera clip 4.0 m
    floor_prior_z: float = -1.05     # floor z relative to the camera (set per frame from the pose)
    floor_band: float = 0.35         # RANSAC candidates within this of the prior (5 deg lean at 3.5 m ~ 0.3 m)
    floor_tol: float = 0.02
    floor_max_tilt: float = 0.25     # rad
    ransac_iters: int = 60
    min_floor_points: int = 150
    seed: int = 0


def depth_to_points(depth, K, prm: LowObstacleParams):
    """(gurdy3) -> (optical points (N, 3), pixel (N, 2) u, v) of valid depth pixels in [min_range, max_range]."""
    fx, fy, cx, cy = K
    H, W = depth.shape[:2]
    vs, us = np.mgrid[0:H:prm.stride, 0:W:prm.stride]
    z = depth[vs, us].astype(float)
    ok = np.isfinite(z) & (z >= prm.min_range) & (z <= prm.max_range)
    u, v, z = us[ok].astype(float), vs[ok].astype(float), z[ok]
    return np.stack([(u - cx) / fx * z, (v - cy) / fy * z, z], axis=1), np.stack([u, v], axis=1)


def fit_floor(pts, prm: LowObstacleParams):
    """(gurdy3) RANSAC plane among points near the prior floor (z = floor_prior_z). -> (n, d, fitted, inlier mask)."""
    prior = (np.array([0.0, 0.0, 1.0]), -prm.floor_prior_z)
    cand = np.abs(pts[:, 2] - prm.floor_prior_z) <= prm.floor_band
    P = pts[cand]
    if len(P) < prm.min_floor_points:
        return prior[0], prior[1], False, np.abs(pts @ prior[0] + prior[1]) <= prm.floor_tol
    rng = np.random.default_rng(prm.seed)
    best_n, best_d, best_cnt = None, None, -1
    for _ in range(prm.ransac_iters):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a)
        nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n = n / nn
        if n[2] < 0:
            n = -n
        if math.acos(min(1.0, n[2])) > prm.floor_max_tilt:
            continue
        d = -float(n @ a)
        cnt = int(np.sum(np.abs(P @ n + d) <= prm.floor_tol))
        if cnt > best_cnt:
            best_n, best_d, best_cnt = n, d, cnt
    if best_n is None or best_cnt < prm.min_floor_points:
        return prior[0], prior[1], False, np.abs(pts @ prior[0] + prior[1]) <= prm.floor_tol
    inl = np.abs(P @ best_n + best_d) <= prm.floor_tol                 # least-squares refit on the inliers
    Q = P[inl]
    c = Q.mean(axis=0)
    _, _, vt = np.linalg.svd(Q - c, full_matrices=False)
    n = vt[-1] if vt[-1][2] > 0 else -vt[-1]
    d = -float(n @ c)
    return n, d, True, np.abs(pts @ n + d) <= prm.floor_tol


def _rot_to_z(n):
    """Rotation taking unit vector n onto +z (Rodrigues)."""
    z = np.array([0.0, 0.0, 1.0])
    v = np.cross(n, z)
    s, c = np.linalg.norm(v), float(n @ z)
    if s < 1e-9:
        return np.eye(3)
    k = v / s
    Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + s * Kx + (1 - c) * (Kx @ Kx)


def _r_map_optical(cam, yaw):
    return np.array(cam.rotation(yaw), float)


class LowObstacleLayer:
    def __init__(self, grid: G.Grid, u: dict, prm: LowObstacleParams | None = None):
        self.grid = G.Grid(grid.w, grid.h, grid.res, grid.origin)
        self.u = u
        self.prm = prm or LowObstacleParams()
        self.count = np.zeros(grid.w * grid.h, np.int16)
        self.height: dict = {}                     # cell -> max height above the floor seen there
        self.frames = 0
        self.last = {}                             # diagnostics of the last frame

    def update(self, t: float, depth: np.ndarray, cam, pose, lidar_map: G.Grid | None = None) -> None:
        """pose = (x, y, z, yaw) of the drone body when the depth image was taken. lidar_map: points in a cell that is
        occupied in it, or next to one, are left to the lidar (walls are tall; quantised wall faces one cell in front of
        the wall closed the doors in the first mock run)."""
        x, y, z, yaw = pose
        prm = self.prm
        c = np.array(cam.mounted((x, y, z), yaw), float)
        K = (cam.fx, cam.fx, cam.width / 2, cam.height / 2)
        p_opt, uv = depth_to_points(depth, K, prm)
        self.frames += 1
        if len(p_opt) == 0:
            return
        R = _r_map_optical(cam, yaw)
        P = p_opt @ R.T                                         # relative to the camera, map axes (no lean)
        prm.floor_prior_z = -c[2]
        n, d, fitted, _ = fit_floor(P, prm)
        h = P @ n + d                                          # height above the (fitted) floor
        Pc = P @ _rot_to_z(n).T if fitted else P               # lean-corrected directions
        top = z + self.u["low_obstacle_lidar_above_m"]
        obst = (h >= self.u["low_obstacle_min_h_m"]) & (h <= top)
        g = self.grid
        hit_cells = {}
        near_wall = self._near_lidar(lidar_map)
        for (px, py, _), hh in zip(Pc[obst], h[obst]):
            ix, iy = g.to_cell(c[0] + px, c[1] + py)
            if g.inside(ix, iy):
                k = iy * g.w + ix
                if near_wall is not None and near_wall[k]:
                    continue
                hit_cells[k] = max(hit_cells.get(k, 0.0), float(hh))
        for k, hh in hit_cells.items():
            self.count[k] = min(self.count[k] + 1, 50)
            self.height[k] = max(self.height.get(k, 0.0), hh)
        cleared = self._clear_seen_through(depth, cam, c, R, set(hit_cells))
        self.last = {"t": t, "points": int(len(P)), "obstacle_points": int(obst.sum()), "cells_hit": len(hit_cells),
                     "floor_fitted": bool(fitted), "tilt_deg": round(math.degrees(math.acos(min(1.0, float(n[2])))), 2),
                     "cleared": cleared}

    def _near_lidar(self, lidar_map):
        """Cells that are occupied in the lidar map or 8-adjacent to one (cached per map content)."""
        if lidar_map is None:
            return None
        key = hash(tuple(lidar_map.cells))
        if getattr(self, "_nw_key", None) != key:
            g = lidar_map
            occ = np.array([v == G.OCC for v in g.cells]).reshape(g.h, g.w)
            near = occ.copy()
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    sh = np.zeros_like(occ)
                    ys, yd = (slice(max(dy, 0), g.h + min(dy, 0)), slice(max(-dy, 0), g.h + min(-dy, 0)))
                    xs, xd = (slice(max(dx, 0), g.w + min(dx, 0)), slice(max(-dx, 0), g.w + min(-dx, 0)))
                    sh[yd, xd] = occ[ys, xs]
                    near |= sh
            self._nw, self._nw_key = near.ravel(), key
        return self._nw

    def _clear_seen_through(self, depth, cam, c, R, hit_now: set, margin: float = 0.15) -> int:
        g, cleared = self.grid, 0
        Rt = R.T
        f, cx, cy = cam.fx, cam.width / 2, cam.height / 2
        H, Wd = depth.shape[:2]
        for k in np.nonzero(self.count)[0]:
            k = int(k)
            if k in hit_now:
                continue
            wx, wy = g.to_world(k % g.w, k // g.w)
            hz = self.height.get(k, 0.1) / 2                    # middle of what was seen in the cell
            q = Rt @ (np.array([wx, wy, hz]) - c)
            if q[2] < self.prm.min_range or q[2] > self.prm.max_range:
                continue
            st = self.prm.stride                               # the sampled pixel grid (the mock renders only that)
            u = int(round((f * q[0] / q[2] + cx) / st)) * st
            v = int(round((f * q[1] / q[2] + cy) / st)) * st
            if 0 <= u < Wd and 0 <= v < H:
                m = depth[v, u]
                if not np.isfinite(m) or m > q[2] + margin:        # looking THROUGH it (or past it into nothing)
                    self.count[k] = 0
                    self.height.pop(k, None)
                    cleared += 1
        return cleared

    def recorded(self) -> list:
        """Every cell seen (>= min_hits frames) with something between the floor and the lidar plane."""
        return [int(k) for k in np.nonzero(self.count >= self.u["low_obstacle_min_hits"])[0]]

    def block_height(self) -> float:
        u = self.u
        return u["cruise_alt_m"] - u["low_obstacle_gear_m"] - u["low_obstacle_margin_m"]

    def occupied(self) -> list:
        """Recorded cells that BLOCK planning: something there reaches above the drone's lowest point minus a margin."""
        hb = self.block_height()
        return [k for k in self.recorded() if self.height.get(k, 0.0) >= hb]
