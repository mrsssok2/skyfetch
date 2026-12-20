"""S3 exploration report: door crossings from the ground-truth track, rooms explored, doors found in the drone's map."""
import math

from skyfetch_core import grid as G
from skyfetch_core import world_spec as W
from skyfetch_core.config import load_yaml
from skyfetch_core.doors import align_path, find_doorways
from skyfetch_core.planner import plan
from skyfetch_core.s3_report import crossings, doors_found, rooms_explored

U = load_yaml("mission.yaml")["uav"]


def _line(a, b, n, z=1.0, lat=0.0, t0=0.0):
    out = []
    for i in range(n + 1):
        x = a[0] + (b[0] - a[0]) * i / n
        y = a[1] + (b[1] - a[1]) * i / n
        out.append((t0 + i * 0.05, x, y + lat, z))
    return out


def test_crossings_split_per_pass_with_direction_lateral_gap_and_contacts():
    track = _line((3.0, 2.0), (5.0, 2.0), 200, lat=0.03) + _line((5.0, 2.0), (3.0, 2.0), 200, lat=-0.01, t0=20.0)
    contacts = [(5.0, ["skyfetch_lab_walls::wall_0::wall_0_col|x500_lidar_0::base_link::c"])]
    cs = crossings(track, contacts)
    assert [(c["door"], c["direction"]) for c in cs] == [("A-B", "A->B"), ("A-B", "B->A")]
    assert abs(cs[0]["max_off_centre_m"] - 0.03) < 1e-9 and abs(cs[1]["max_off_centre_m"] - 0.01) < 1e-9
    assert cs[0]["contact_msgs"] == 1 and cs[1]["contact_msgs"] == 0
    assert abs(cs[0]["min_prop_gap_m"] - (0.47 - W.UAV_RADIUS_M)) < 1e-6
    assert cs[0]["too_tight"] and not cs[1]["too_tight"]          # contact -> too tight


def test_a_visit_to_the_zone_that_does_not_cross_is_not_a_crossing():
    track = _line((3.0, 2.0), (3.8, 2.0), 50) + _line((3.8, 2.0), (3.0, 2.0), 50, t0=5.0)
    cs = crossings(track, [])
    assert len(cs) == 1 and cs[0]["direction"] == "A->A (no crossing)"


def test_rooms_explored_and_doors_found():
    truth = G.truth_grid(0.1)
    known = G.Grid(truth.w, truth.h, truth.res, truth.origin)
    for k, v in enumerate(truth.cells):                       # room A known, the rest unknown
        x, y = truth.to_world(k % truth.w, k // truth.w)
        if W.room_of(x, y) == "A" or v == G.OCC:
            known.cells[k] = v
    r = rooms_explored(truth, known)
    assert r["A"]["free_known_pct"] > 95 and r["B"]["free_known_pct"] == 0.0
    ev = [(1.0, "door_crossing", "3.99,2.01"), (2.0, "door_crossing", "6.00,3.97"), (3.0, "land", "x")]
    f = doors_found(ev)
    assert [d["door"] for d in f] == ["A-B", "B-C"]
    assert abs(f[0]["lateral_err_m"] - 0.01) < 1e-9 and abs(f[1]["along_err_m"] - 0.03) < 1e-9
    m = doors_found([(4.0, "door_measured", "4.010,6.005,1.000")] + ev, "door_measured")   # from the live scan
    assert [d["door"] for d in m] == ["C-D"] and abs(m[0]["lateral_err_m"] - 0.005) < 1e-9


def test_align_path_detects_doors_on_the_fine_grid_when_given():
    coarse = G.truth_grid(0.1)
    fine = G.truth_grid(0.05)
    blocked = G.blocked_mask(coarse, U["wall_clearance_m"], True)
    ix, iy = coarse.to_cell(4.0, 2.45)                        # an extra wall cell on one jamb of the COARSE map only
    coarse.set(ix, iy, G.OCC)
    pts = plan(coarse, (2.0, 2.0), (6.0, 2.0), U["wall_clearance_m"], blocked=blocked)
    _, d_coarse = align_path(coarse, blocked, pts, U)
    _, d_fine = align_path(coarse, blocked, pts, U, detect_grid=fine)
    assert abs(d_fine[0]["centre"][1] - 2.0) < 0.005
    assert abs(d_coarse[0]["centre"][1] - 2.0) > abs(d_fine[0]["centre"][1] - 2.0)


def test_gap_kind_splits_door_zones_from_open_space():
    from skyfetch_core.s3_report import gap_kind
    assert gap_kind(4.0, 2.0) == "door" and gap_kind(6.0, 4.3) == "door"
    assert gap_kind(5.33, 7.565) == "open"            # explore run 3 near-miss along room C's north wall
    assert gap_kind(2.0, 2.0) == "open" and gap_kind(4.0, 3.2) == "open"
