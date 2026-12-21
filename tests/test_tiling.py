import numpy as np
import pytest

from skyfetch_core import tiling as T
from skyfetch_core.detector import Detection


def test_tiles_cover_the_frame_with_overlap():
    tiles = T.tiles(320, 240)
    assert len(tiles) == 4
    cov = np.zeros((240, 320), bool)
    for x0, y0, w, h in tiles:
        cov[y0:y0 + h, x0:x0 + w] = True
        assert w == T.TILE_W and h == T.TILE_H
    assert cov.all()
    xs = sorted({t[0] for t in tiles}); ys = sorted({t[1] for t in tiles})
    assert xs[0] + T.TILE_W - xs[1] >= 30 and ys[0] + T.TILE_H - ys[1] >= 20        # overlap for objects on a seam


def test_tile_boxes_map_back_and_merge_with_class_aware_nms():
    full = [Detection(9, "can", 0.5, (100, 100, 110, 112))]
    tile = (140, 105, T.TILE_W, T.TILE_H)
    td = [Detection(9, "can", 0.8, (-42, -7, -28, 9)), Detection(7, "small_box", 0.6, (20, 20, 30, 30))]   # can -> (98, 98, 112, 114)
    mapped = T.from_tile(td, tile)
    assert mapped[1].box == pytest.approx((160, 125, 170, 135))
    merged = T.merge(full + mapped, iou=0.5)
    names = sorted((d.name, round(d.score, 2)) for d in merged)
    assert names == [("can", 0.8), ("small_box", 0.6)]            # the two can boxes overlap: the stronger one stays


def test_threshold_filter():
    d = [Detection(9, "can", 0.2, (0, 0, 5, 5)), Detection(9, "can", 0.4, (50, 50, 55, 55))]
    assert [x.score for x in T.above(d, 0.25)] == [0.4]
