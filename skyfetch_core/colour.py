"""Colour of a detected small object (det_v32_s has no colour classes; S4 plan A2, user 2026-12-21).

Hue vote inside the central part of the detection box, restricted to the colours that the detected class exists in
(world_spec.SMALL). Reference colours = the main paint of gurdy3's object models (ros2_ws/src/gurdy_gazebo/models/
small_*, gurdy3 10c0ea8; docs/provenance.md). Grey pixels (floor, shadow, metal) are ignored; 'silver' is chosen when
the class allows it and almost no pixel is saturated. Returns (colour or None, share of the winning vote).
"""
from __future__ import annotations

import colorsys

import numpy as np

from skyfetch_core import world_spec as W

REF_RGB = {"blue": (0.08, 0.30, 0.95), "green": (0.10, 0.75, 0.20), "red": (0.90, 0.08, 0.08),
           "silver": (0.76, 0.77, 0.80), "yellow": (0.98, 0.85, 0.05), "lime": (0.65, 0.95, 0.10),
           "orange": (1.00, 0.45, 0.02), "pink": (0.98, 0.40, 0.70), "dark_green": (0.05, 0.40, 0.15),
           "purple": (0.60, 0.20, 0.85)}
REF_HUE = {c: colorsys.rgb_to_hsv(*rgb)[0] * 360.0 for c, rgb in REF_RGB.items() if c != "silver"}
SAT_MIN, VAL_MIN = 0.35, 0.12      # a pixel votes only if it is coloured (not floor / shadow / grey)
HUE_TOL_DEG = 20.0                 # a vote counts only within this of the nearest allowed reference hue
MIN_SHARE = 0.5                    # the winning colour must hold at least half of the votes
CORE = 0.6                         # use the central 60 % of the box (width and height)


def _hsv(rgb: np.ndarray):
    x = rgb.astype(np.float32) / 255.0
    mx, mn = x.max(-1), x.min(-1)
    d = mx - mn
    sat = np.where(mx > 0, d / np.maximum(mx, 1e-9), 0.0)
    r, g, b = x[..., 0], x[..., 1], x[..., 2]
    h = np.zeros_like(mx)
    m = d > 1e-9
    rr = m & (mx == r)
    gg = m & (mx == g) & ~rr
    bb = m & ~rr & ~gg
    h[rr] = ((g - b)[rr] / d[rr]) % 6
    h[gg] = (b - r)[gg] / d[gg] + 2
    h[bb] = (r - g)[bb] / d[bb] + 4
    return h * 60.0, sat, mx


def classify(rgb: np.ndarray, box, cls: str):
    """rgb: HxWx3 uint8 image; box: x1, y1, x2, y2 (pixels); cls: detected class."""
    allowed = W.SMALL[cls][0] if cls in W.SMALL else tuple(REF_HUE)
    x1, y1, x2, y2 = box
    cx, cy, hw, hh = (x1 + x2) / 2, (y1 + y2) / 2, (x2 - x1) * CORE / 2, (y2 - y1) * CORE / 2
    h, w = rgb.shape[:2]
    a, b = int(max(0, np.floor(cy - hh))), int(min(h, np.ceil(cy + hh)))
    c, d = int(max(0, np.floor(cx - hw))), int(min(w, np.ceil(cx + hw)))
    patch = rgb[a:max(b, a + 1), c:max(d, c + 1)]
    if patch.size == 0:
        return None, 0.0
    hue, sat, val = _hsv(patch)
    coloured = (sat >= SAT_MIN) & (val >= VAL_MIN)
    n_all = coloured.size
    chrom = [col for col in allowed if col in REF_HUE]
    if "silver" in allowed and coloured.sum() < 0.1 * n_all:
        bright = (sat < 0.2) & (val > 0.45)
        return ("silver", float(bright.mean())) if bright.mean() > 0.3 else (None, 0.0)
    hs = hue[coloured]
    if hs.size == 0 or not chrom:
        return None, 0.0
    ref = np.array([REF_HUE[col] for col in chrom])
    diff = np.abs((hs[:, None] - ref[None, :] + 180.0) % 360.0 - 180.0)
    best = diff.argmin(1)
    ok = diff[np.arange(len(hs)), best] <= HUE_TOL_DEG
    if not ok.any():
        return None, 0.0
    votes = np.bincount(best[ok], minlength=len(chrom))
    k = int(votes.argmax())
    share = float(votes[k] / ok.sum())
    return (chrom[k], share) if share >= MIN_SHARE else (None, share)
