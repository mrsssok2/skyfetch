from skyfetch_core import grid as G
from skyfetch_core.occupancy import coverage, fill_grid


def test_fill_from_finer_grid_with_offset():
    tgt = G.Grid(4, 4, 0.1, (0.0, 0.0))
    # 0.05 m source, origin (0, 0), 8 x 8: one occupied source cell at (0.12, 0.12) -> target cell (1, 1)
    data = [0] * 64
    data[2 * 8 + 2] = 100
    data[7 * 8 + 7] = -1
    fill_grid(tgt, data, 8, 8, 0.05, (0.0, 0.0))
    assert tgt.get(1, 1) == G.OCC
    assert tgt.get(0, 0) == G.FREE
    assert tgt.get(3, 3) == G.FREE          # 3 of 4 source cells free, one unknown


def test_unknown_and_outside():
    tgt = G.Grid(2, 2, 0.1, (0.0, 0.0))
    # source row 0 (unknown) lies below the target (y < 0); source row 1 (free) lands in target row 0
    fill_grid(tgt, [-1] * 4 + [0] * 4, 4, 2, 0.05, (0.0, -0.05))
    assert tgt.cells == [G.FREE, G.FREE, G.UNKNOWN, G.UNKNOWN]


def test_coverage_against_truth():
    truth = G.truth_grid()
    cov = coverage(truth, truth)
    assert cov["free_known_pct"] == 100.0 and cov["walls_known_pct"] == 100.0 and cov["false_occ_cells"] == 0
    empty = G.Grid(truth.w, truth.h, truth.res, truth.origin)
    assert coverage(truth, empty)["free_known_pct"] == 0.0


def test_truth_roundtrip_through_slam_resolution():
    """The mission node path: a 0.05 m slam map (offset origin) of the truth world converts back to the truth grid."""
    truth = G.truth_grid()
    res, ox, oy = 0.05, truth.origin[0] - 0.5, truth.origin[1] - 0.25
    w, h = int(truth.w * 2 + 20), int(truth.h * 2 + 10)
    data = []
    for j in range(h):
        for i in range(w):
            x, y = ox + (i + 0.5) * res, oy + (j + 0.5) * res
            ix, iy = truth.to_cell(x, y)
            data.append(truth.cells[iy * truth.w + ix] if truth.inside(ix, iy) else -1)
    out = fill_grid(G.Grid(truth.w, truth.h, truth.res, truth.origin), data, w, h, res, (ox, oy))
    assert out.cells == truth.cells
