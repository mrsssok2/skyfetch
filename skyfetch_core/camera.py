"""Pinhole camera on the drone (forward, pitched down). Optical frame: z forward, x right, y down. Pure Python."""
from __future__ import annotations

import math
from dataclasses import dataclass


def _mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _mat_vec(a, v):
    return tuple(sum(a[i][k] * v[k] for k in range(3)) for i in range(3))


def _transpose(a):
    return [[a[j][i] for j in range(3)] for i in range(3)]


@dataclass
class Camera:
    width: int = 320
    height: int = 240
    hfov: float = 1.047
    pitch_down: float = 0.6        # rad below the horizon
    range_m: float = 4.0
    mount: tuple = (0.0, 0.0, 0.0)  # optical centre in the body frame (FLU), metres (S4: 0.12, 0, 0.05)

    @property
    def fx(self) -> float:
        return (self.width / 2) / math.tan(self.hfov / 2)

    def rotation(self, yaw: float):
        """R_map_from_optical for a drone at ENU yaw `yaw`."""
        # optical -> body (FLU), camera looking along body x: z_opt -> x_b, x_opt -> -y_b, y_opt -> -z_b
        r_b_o = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]
        p = self.pitch_down                       # rotation about body y by +p tilts x down (FLU, right-handed)
        r_pitch = [[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]]
        c, s = math.cos(yaw), math.sin(yaw)
        r_yaw = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
        return _mat_mul(r_yaw, _mat_mul(r_pitch, r_b_o))

    def mounted(self, body_pos, yaw: float):
        """Optical centre in the map for a drone body at body_pos with ENU yaw."""
        c, s = math.cos(yaw), math.sin(yaw)
        mx, my, mz = self.mount
        return (body_pos[0] + c * mx - s * my, body_pos[1] + s * mx + c * my, body_pos[2] + mz)

    def project(self, point, cam_pos, yaw: float):
        """Map point -> (u, v, depth) or None if behind / outside the image / beyond range. cam_pos = the drone body
        position (the mount offset is applied here)."""
        cam_pos = self.mounted(cam_pos, yaw)
        r = _transpose(self.rotation(yaw))
        d = (point[0] - cam_pos[0], point[1] - cam_pos[1], point[2] - cam_pos[2])
        x, y, z = _mat_vec(r, d)
        if z <= 0.05 or math.sqrt(x * x + y * y + z * z) > self.range_m:
            return None
        f = self.fx
        u, v = self.width / 2 + f * x / z, self.height / 2 + f * y / z
        if not (0 <= u < self.width and 0 <= v < self.height):
            return None
        return (u, v, z)

    def ray(self, u: float, v: float, yaw: float):
        f = self.fx
        return _mat_vec(self.rotation(yaw), ((u - self.width / 2) / f, (v - self.height / 2) / f, 1.0))

    def backproject(self, u: float, v: float, depth: float, cam_pos, yaw: float):
        """(u, v, depth along the optical axis) -> map point. cam_pos = the drone body position."""
        cam_pos = self.mounted(cam_pos, yaw)
        d = self.ray(u, v, yaw)
        return (cam_pos[0] + d[0] * depth, cam_pos[1] + d[1] * depth, cam_pos[2] + d[2] * depth)

    def floor_hit(self, u: float, v: float, cam_pos, yaw: float, floor_z: float = 0.0):
        """Fallback without depth: intersect the pixel ray with the floor plane. cam_pos = the drone body position."""
        cam_pos = self.mounted(cam_pos, yaw)
        d = self.ray(u, v, yaw)
        if d[2] >= -1e-6:
            return None
        k = (floor_z - cam_pos[2]) / d[2]
        return (cam_pos[0] + d[0] * k, cam_pos[1] + d[1] * k, floor_z)

    def footprint_rays(self, n: int = 7):
        """Ground-distance band [near, far] and the n ray yaw offsets across the horizontal FOV."""
        offs = [-self.hfov / 2 + self.hfov * i / (n - 1) for i in range(n)]
        vhalf = math.atan(math.tan(self.hfov / 2) * self.height / self.width)
        return offs, self.pitch_down - vhalf, self.pitch_down + vhalf
