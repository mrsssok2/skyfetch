import numpy as np
import pytest

from skyfetch_core import colour as C
from skyfetch_core import world_spec as W


def _patch(rgb, scale=1.0, grey_frac=0.4, seed=0):
    rng = np.random.default_rng(seed)
    img = np.full((40, 40, 3), 120, np.uint8)                        # grey floor
    obj = np.clip(np.array(rgb) * 255 * scale, 0, 255).astype(np.uint8)
    mask = rng.random((40, 40)) >= grey_frac
    img[mask] = obj
    img = np.clip(img.astype(int) + rng.integers(-6, 7, img.shape), 0, 255).astype(np.uint8)   # sensor noise
    return img


@pytest.mark.parametrize("cls", list(W.SMALL))
def test_every_allowed_colour_of_every_class_under_dim_and_bright_light(cls):
    for col in W.SMALL[cls][0]:
        for scale in (0.45, 0.7, 1.0):
            got, share = C.classify(_patch(C.REF_RGB[col], scale), (0, 0, 40, 40), cls)
            assert got == col, (cls, col, scale, got, share)


def test_grey_patch_has_no_colour_and_class_restriction_applies():
    assert C.classify(np.full((30, 30, 3), 110, np.uint8), (0, 0, 30, 30), "small_box") == (None, 0.0)
    # a purple patch read as a mini_cone (no purple cone exists) must not be called purple
    got, _ = C.classify(_patch(C.REF_RGB["purple"]), (0, 0, 40, 40), "mini_cone")
    assert got != "purple"


def test_red_and_orange_toolbox_are_separated():
    assert C.classify(_patch(C.REF_RGB["red"], 0.6), (0, 0, 40, 40), "mini_toolbox")[0] == "red"
    assert C.classify(_patch(C.REF_RGB["orange"], 0.6), (0, 0, 40, 40), "mini_toolbox")[0] == "orange"
