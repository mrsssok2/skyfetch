"""2x2 tiling for small objects (S4 offline study, user 2026-12-21): each overlapping tile of the 320x240 frame is
letterboxed into the detector's 256x320 input, so objects appear ~1.8x larger; tile boxes are mapped back to the frame
and merged with the full-frame boxes by class-aware NMS. ~5x the detector time per frame (full + 4 tiles)."""
from __future__ import annotations

import numpy as np

from skyfetch_core.detector import Detection, nms

TILE_W, TILE_H = 180, 135          # 320x240 in 2x2 with 40 / 30 px overlap


def tiles(w: int = 320, h: int = 240):
    return [(x0, y0, TILE_W, TILE_H) for y0 in (0, h - TILE_H) for x0 in (0, w - TILE_W)]


def from_tile(dets, tile) -> list:
    x0, y0, _w, _h = tile
    return [Detection(d.cls, d.name, d.score, (d.box[0] + x0, d.box[1] + y0, d.box[2] + x0, d.box[3] + y0)) for d in dets]


def merge(dets, iou: float = 0.5) -> list:
    if not dets:
        return []
    boxes = np.array([d.box for d in dets], float)
    off = np.array([d.cls for d in dets], float)[:, None] * 10000.0
    keep = nms(boxes + off, np.array([d.score for d in dets]), iou)
    return [dets[i] for i in keep]


def above(dets, conf: float) -> list:
    return [d for d in dets if d.score >= conf]


def detect_tiled(det, rgb) -> list:
    """Full frame + the 4 tiles (det = skyfetch_core.detector.OnnxDetector; its own conf applies to every pass)."""
    out = list(det(rgb))
    for t in tiles(rgb.shape[1], rgb.shape[0]):
        x0, y0, w, h = t
        out += from_tile(det(np.ascontiguousarray(rgb[y0:y0 + h, x0:x0 + w])), t)
    return merge(out, det.iou)
