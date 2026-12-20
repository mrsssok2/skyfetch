"""Door centreline from the live lidar scan + never crossing a door unaligned (user 2026-12-20, after explore run 1).

User decisions:
  2) At the alignment point (door_approach_m before the door), measure the two door edges in the live lidar scan and
     use that centreline. If both edges are not seen clearly, the door counts as NOT aligned.
  3) Never cross a door unaligned. If alignment fails: hover, re-measure once, then try another route or stop the
     mission and report (event door_align_failed).
Scans here are exact ray casts against the world's wall rectangles (the S3 lidar: 360 rays, 0.2-8 m, no noise).
"""
import math

import pytest

from skyfetch_core import frames
from skyfetch_core import grid as G
from skyfetch_core import world_spec as W
from skyfetch_core.config import load_yaml
from skyfetch_core.door_scan import DoorGate, lidar_angles, measure_door, scan_rects
from skyfetch_core.flight import Flight
from skyfetch_core.px4_mock import Px4Mock
from skyfetch_core.safety import SafetyFilter

CFG = load_yaml("mission.yaml")
U = CFG["uav"]
RECTS = W.wall_rects()
ANG = lidar_angles()
DT = 0.05


def _door(name):
    """(centre, normal for crossing in +axis direction, lateral unit)."""
    axis, c, lo, hi = W.DOORS[name]
    m = (lo + hi) / 2
    return ((c, m), (1.0, 0.0), (0.0, 1.0)) if axis == "x" else ((m, c), (0.0, 1.0), (1.0, 0.0))


def _cases():
    for name in W.DOORS:
        c, n, t = _door(name)
        for sgn in (1.0, -1.0):
            yield name, c, (n[0] * sgn, n[1] * sgn), t


def _scan(x, y, yaw=0.0, drop=None):
    angs = [yaw + a for a in ANG]
    r = scan_rects(RECTS, x, y, angs)
    if drop:
        r = [math.inf if drop(x + ri * math.cos(a), y + ri * math.sin(a)) else ri for a, ri in zip(angs, r)]
    return angs, r


def _rot(v, deg):
    a = math.radians(deg)
    return (v[0] * math.cos(a) - v[1] * math.sin(a), v[0] * math.sin(a) + v[1] * math.cos(a))


# ---- the scan itself ---------------------------------------------------------------------------------------------
def test_scan_rects_hits_the_wall_face():
    r = scan_rects(RECTS, 2.0, 1.0, [0.0, math.pi / 2, math.pi])
    assert abs(r[0] - 1.95) < 1e-9          # wall x = 4 is 0.10 thick: face at 3.95 (y = 1 is not in door A-B)
    assert abs(r[1] - 7.0) < 1e-9           # x = 2 is inside door D-A (x 1.5-2.5): through it to the outer wall y = 8
    assert abs(r[2] - 2.0) < 1e-9           # outer wall at x = 0


def test_lidar_angles_match_the_s3_lidar():
    assert len(ANG) == 360
    assert abs(ANG[0] + 3.14159) < 1e-9 and abs(ANG[-1] - 3.14159) < 1e-9


# ---- measurement ------------------------------------------------------------------------------------------------
def test_measures_every_door_both_ways_from_the_alignment_point():
    """From the alignment point, with the map's door guess off like on the real lidar map (explore run 1: lateral up
    to 0.07 m, along up to 0.14 m, plus a 3 deg normal error), the scan gives the true centreline."""
    L = U["door_approach_m"]
    for name, c, n, t in _cases():
        for off in (0.0, 0.07, -0.07):                       # the drone itself is off the true centreline too
            x, y = c[0] - n[0] * L + t[0] * off, c[1] - n[1] * L + t[1] * off
            guess = (c[0] + t[0] * 0.07 + n[0] * 0.14, c[1] + t[1] * 0.07 + n[1] * 0.14)
            angs, r = _scan(x, y, yaw=math.atan2(n[1], n[0]))
            d, why = measure_door(x, y, angs, r, guess, _rot(n, 3.0), U)
            assert d is not None, (name, n, off, why)
            lat = (d.centre[0] - c[0]) * t[0] + (d.centre[1] - c[1]) * t[1]
            assert abs(lat) <= 0.01, (name, n, off, lat)
            assert d.normal[0] * n[0] + d.normal[1] * n[1] > math.cos(math.radians(0.5)), (name, d.normal)
            assert abs(d.width - 1.0) <= 0.02, (name, d.width)


def test_an_edge_that_is_not_seen_clearly_fails():
    """Lidar returns missing around one jamb (e.g. dropout / something dark): the edge is not clear -> no centreline."""
    c, n, t = _door("A-B")
    x, y = c[0] - U["door_approach_m"], c[1]
    angs, r = _scan(x, y, drop=lambda px, py: px < 4.2 and py > 2.3 and py < 3.0)
    d, why = measure_door(x, y, angs, r, c, n, U)
    assert d is None and "edge" in why, why


def test_a_wall_missing_on_one_side_fails():
    c, n, t = _door("A-B")
    x, y = c[0] - U["door_approach_m"], c[1]
    angs, r = _scan(x, y, drop=lambda px, py: px < 4.2 and py < 1.5)       # no wall returns left of the door
    d, why = measure_door(x, y, angs, r, c, n, U)
    assert d is None, why


def test_a_gap_too_narrow_to_be_the_door_fails():
    c, n, t = _door("A-B")
    x, y = c[0] - U["door_approach_m"], c[1]
    rects = RECTS + [(3.95, 4.05, 1.5, 1.85)]                 # something in the doorway: 0.65 m left
    angs = list(ANG)
    d, why = measure_door(x, y, angs, scan_rects(rects, x, y, angs), c, n, U)
    assert d is None and "width" in why, why


def test_a_gap_far_from_the_map_door_is_not_this_door():
    c, n, t = _door("A-B")
    x, y = c[0] - U["door_approach_m"], c[1]
    angs, r = _scan(x, y)
    d, why = measure_door(x, y, angs, r, (c[0], c[1] + 0.4), n, U)        # map says 0.4 m away (> max shift)
    assert d is None and "shift" in why, why


# ---- the gate in the flight: measure -> realign on the measured centreline -> cross ---------------------------
def _flight(at):
    px = Px4Mock(frames.enu_to_ned((at[0], at[1], 0.0)))
    f = Flight(px, SafetyFilter(), CFG)
    t = 0.0
    f.takeoff(t, 1.0)
    while not (f.mode == "takeoff" and f.done()):
        f.tick(t, DT); px.step(t, DT); t += DT
    return px, f, t


class _Run:
    """Flight + DoorGate + exact scans at 5 Hz from the true pose; `blind(attempt)` blanks returns per attempt."""
    def __init__(self, at, blind=None):
        self.px, self.f, self.t = _flight(at)
        self.events = []
        self.scan = None
        self.blind = blind
        self.gate = DoorGate(U, lambda: self.scan, lambda k, r="": self.events.append((round(self.t, 2), k, r)))
        self.f.gate = self.gate
        self.next_scan = self.t
        self.track = []

    def run(self, path, t_max=200.0):
        self.f.follow(path, 1.0)
        while not self.f.done() and self.f.door_failed is None:
            if self.t >= self.next_scan:
                st = self.f.state()
                drop = self.blind(self.gate.attempt) if self.blind else None
                angs, r = _scan(st.x, st.y, self.f.heading_enu(), drop)
                self.scan = (self.t, st.x, st.y, angs, r)
                self.next_scan += 0.2
            self.f.tick(self.t, DT); self.px.step(self.t, DT); self.t += DT
            st = self.f.state()
            self.track.append((st.x, st.y))
            assert self.t < t_max
        return self


def _ab_path(guess=(4.0, 2.07)):
    """align_path-shaped waypoints for A -> B with the door centre taken from a map that is 0.07 m off laterally."""
    L, v = U["door_approach_m"], U["door_cross_speed_mps"]
    door = {"centre": guess, "normal": (1.0, 0.0), "width": 1.0}
    return [(2.0, 2.0), (guess[0] - L, guess[1], None, U["door_align_tol_m"], "approach", door),
            (guess[0], guess[1], v, None, "door"), (guess[0] + L, guess[1], v, None, "exit")]


def _max_off_in_door(track, name="A-B"):
    x0, x1, y0, y1 = W.door_zone(name)
    c, n, t = _door(name)
    return max((abs((x - c[0]) * t[0] + (y - c[1]) * t[1]) for x, y in track if x0 <= x <= x1 and y0 <= y <= y1),
               default=None)


def test_gate_crosses_on_the_measured_centreline_not_the_map_one():
    r = _Run((2.0, 2.0)).run(_ab_path())
    assert r.f.door_failed is None and abs(r.f.state().x - 5.2) < U["arrive_tol_m"]
    off = _max_off_in_door(r.track)
    assert off is not None and off <= U["door_align_tol_m"], off      # map guess was 0.07 m off
    kinds = [e[1] for e in r.events]
    assert kinds.count("door_measured") == 1 and "door_aligned" in kinds and "door_align_failed" not in kinds


def test_gate_waits_for_a_scan_taken_after_it_settled():
    r = _Run((2.0, 2.0))
    r.f.follow(_ab_path(), 1.0)
    r.scan = (0.0, 2.8, 2.0, list(ANG), [1.0] * len(ANG))              # stale scan from before: never used
    seen_measure = None
    while not r.f.done():
        st = r.f.state()
        if r.t >= r.next_scan and st.x > 2.6:
            angs, rr = _scan(st.x, st.y, r.f.heading_enu())
            r.scan = (r.t, st.x, st.y, angs, rr)
            r.next_scan = r.t + 0.2
        r.f.tick(r.t, DT); r.px.step(r.t, DT); r.t += DT
        if seen_measure is None and any(e[1] == "door_measured" for e in r.events):
            seen_measure = r.t
        assert r.t < 200
    assert seen_measure is not None


def test_one_failed_measurement_is_retried_once_then_crossed():
    blind = lambda attempt: (lambda px, py: px < 4.2 and 2.3 < py < 3.0) if attempt == 1 else None
    r = _Run((2.0, 2.0), blind).run(_ab_path())
    kinds = [e[1] for e in r.events]
    assert kinds.count("door_retry") == 1 and kinds.count("door_measured") == 1
    assert r.f.door_failed is None and abs(r.f.state().x - 5.2) < U["arrive_tol_m"]
    assert _max_off_in_door(r.track) <= U["door_align_tol_m"]


def test_two_failed_measurements_hover_and_never_cross():
    blind = lambda attempt: (lambda px, py: px < 4.2 and 2.3 < py < 3.0)
    r = _Run((2.0, 2.0), blind).run(_ab_path())
    assert r.f.door_failed is not None and "edge" in r.f.door_failed["why"]
    assert r.f.mode == "hold"
    assert max(x for x, _ in r.track) < W.door_zone("A-B")[0]          # never entered the door zone
    assert [e[1] for e in r.events].count("door_retry") == 1


def test_flight_without_a_gate_never_crosses_on_align_timeout():
    """Flag off paths have no approach waypoints; a path with one but no gate must still not cross unaligned."""
    px, f, t = _flight((2.0, 2.0))
    f.follow([(2.0, 2.0), (2.8, 2.0, None, 1e-9, "approach"), (3.2, 2.0, 0.25, None, "door")], 1.0)
    t0 = t
    while f.door_failed is None:
        f.tick(t, DT); px.step(t, DT); t += DT
        assert f.carrot[0] <= 2.8 + 1e-9 and t - t0 < 60
    assert any(e[1] == "align_timeout" for e in f.events)


# ---- mission: another route, or stop and report ------------------------------------------------------------------
def _mission(at, blind_door=None, known=True):
    from skyfetch_core.mission import Mission
    px, f, t = _flight(at)
    m = Mission(f, f.safety, CFG, G.truth_grid(), overrides={"door_align_crossing": True})

    def feed(t):
        st = f.state()
        drop = None
        if blind_door:
            zones = [W.door_zone(n) for n in blind_door]
            drop = lambda px_, py_: any(x0 - 0.6 <= px_ <= x1 + 0.6 and y0 - 0.6 <= py_ <= y1 + 0.6
                                        for x0, x1, y0, y1 in zones)
        angs, r = _scan(st.x, st.y, f.heading_enu(), drop)
        m.on_scan(t, st.x, st.y, angs, r)
    return px, f, m, t, feed


def _run_mission(px, f, m, t, feed, until, t_max=600.0):
    nxt = t
    track = []
    while not until():
        if t >= nxt:
            feed(t); nxt += 0.2
        m.tick(t, DT)
        px.step(t, DT)
        t += DT
        st = f.state()
        track.append((st.x, st.y))
        assert t < t_max, (m.state, m.events[-5:])
    return t, track


def _crossed(track, name):
    x0, x1, y0, y1 = W.door_zone(name)
    axis, c, lo, hi = W.DOORS[name]
    k = 0 if axis == "x" else 1
    inside = [p for p in track if x0 <= p[0] <= x1 and y0 <= p[1] <= y1]
    return any(p[k] < c for p in inside) and any(p[k] > c for p in inside)


def test_mission_reroutes_around_a_door_that_cannot_be_aligned():
    """A -> B with door A-B blind to the lidar: hover, re-measure once, then the route through D, C."""
    px, f, m, t, feed = _mission((2.0, 2.0), blind_door=["A-B"])
    m.state = "GOTO"
    assert m._fly_to((6.0, 2.0))
    t, track = _run_mission(px, f, m, t, feed, lambda: f.done() and f.state().x > 5.5)
    kinds = [e[1] for e in m.events]
    assert kinds.count("door_align_failed") == 1 and "door_reroute" in kinds
    assert not _crossed(track, "A-B")
    assert _crossed(track, "D-A") and _crossed(track, "C-D") and _crossed(track, "B-C")
    for name in ("D-A", "C-D", "B-C"):
        assert _max_off_in_door(track, name) <= U["door_align_tol_m"] + 0.01, name


def test_mission_stops_and_reports_when_no_route_is_left():
    px, f, m, t, feed = _mission((2.0, 2.0), blind_door=list(W.DOORS))
    m.ask = {"class": "can", "color": "red"}
    m.state = "EXPLORE_GO"
    m.goal = ("view", 6.0, 2.0, 0.0)
    assert m._fly_to((6.0, 2.0))
    t, track = _run_mission(px, f, m, t, feed, lambda: m.state == "DONE")
    kinds = [e[1] for e in m.events]
    assert "door_align_failed" in kinds and "mission_stopped" in kinds
    assert m.result == "ABORTED"
    assert not any(_crossed(track, n) for n in W.DOORS)


def test_a_door_that_cannot_be_planned_aligned_is_never_flown_unaligned(monkeypatch):
    """Plan time: align_path cannot build approach/exit (here a bogus door inside a wall). Before: the planner path
    was flown with the door UNALIGNED. Now that door is closed for this plan; with no other route there is no path."""
    import skyfetch_core.doors as D
    px, f, m, t, feed = _mission((2.0, 2.0))
    monkeypatch.setattr(D, "_detect", lambda grid, pts, narrow: [D.Doorway((4.0, 3.9), (1.0, 0.0), 1.0)])
    before = list(f.path)
    assert m._fly_to((6.0, 2.0)) is False
    assert f.path == before
    assert any(e[1] == "door_align_failed" for e in m.events)


# ---- no path home: logged, with the map it was decided on ------------------------------------------------------
def test_no_path_home_is_an_event_with_a_map_snapshot():
    """Explore run 1 landed in room D: _go_home found no path to the pad and landed in place without any event, and
    the map was not saved (cause not provable). Now: event no_path_home + snapshot of both maps and the keep-outs."""
    from skyfetch_core.mission import Mission
    px, f, t = _flight((2.0, 6.0))
    g = G.truth_grid()
    for name in ("D-A", "C-D"):                               # room D closed off on the drone's map
        x0, x1, y0, y1 = W.door_zone(name)
        for iy in range(g.h):
            for ix in range(g.w):
                x, y = g.to_world(ix, iy)
                if x0 <= x <= x1 and y0 <= y <= y1:
                    g.set(ix, iy, G.OCC)
    m = Mission(f, f.safety, CFG, g)
    m.state = "EXPLORE_PLAN"
    m._go_home()
    assert m.state == "LANDING"
    ev = [e for e in m.events if e[1] == "no_path_home"]
    assert len(ev) == 1
    snap = m.snapshots[-1]
    assert snap["why"] == "no_path_home" and math.dist(snap["xy"], (2.0, 6.0)) < 0.05
    assert snap["maps"]["mission"]["cells"] == g.cells and "closed_doors" in snap


# ---- explore run 2 (INC-2026-12-20-10): the approach point fell onto the door centre -------------------------
def _cuts(g, pred, val):
    g = g.copy()
    for k in range(len(g.cells)):
        x, y = g.to_world(k % g.w, k // g.w)
        if pred(x, y):
            g.cells[k] = val
    return g


def test_approach_is_not_collapsed_by_blocked_cells_next_to_the_wall():
    """On the 0.1 m SLAM grid, cells just in front of the wall plane can be inside the 0.45 m clearance while the
    door centre is passable. Walking out from the centre stopped there: approach point = door centre."""
    from skyfetch_core.doors import align_path
    g = G.truth_grid()
    blocked = G.blocked_mask(g, U["wall_clearance_m"], True)
    for y in (3.75, 3.85):                                     # clearance artefacts in front of door D-A (A side)
        ix, iy = g.to_cell(2.0, y)
        blocked[iy * g.w + ix] = True
    out, info = align_path(g, blocked, [(2.0, 2.0), (2.0, 6.0)], U)
    assert len(info) == 1
    app = out[info[0]["index"] - 1]
    assert U["door_approach_min_m"] - 1e-9 <= math.dist(app[:2], info[0]["centre"]) <= U["door_approach_m"] + 1e-9
    assert app[1] < 3.0 and app[4] == "approach"


def test_normal_points_from_the_side_we_come_from(monkeypatch):
    """A detection with a normal pointing back at us (a path ending in the door with a backward last segment) must
    still put the approach on OUR side."""
    import skyfetch_core.doors as D
    g = G.truth_grid()
    blocked = G.blocked_mask(g, U["wall_clearance_m"], True)
    monkeypatch.setattr(D, "_detect", lambda grid, pts, narrow: [D.Doorway((2.0, 3.97), (0.0, -1.0), 1.0)])
    out, info = D.align_path(g, blocked, [(1.43, 0.72), (2.0, 6.0)], U)
    app = out[info[0]["index"] - 1]
    assert app[1] < 3.0 and info[0]["normal"][1] > 0


def test_unmapped_far_side_ends_the_path_at_the_approach_point():
    """Room D not mapped yet: no exit -> do not enter the door; fly to the approach point (look through it)."""
    from skyfetch_core.doors import align_path
    g = _cuts(G.truth_grid(), lambda x, y: y > 4.05, G.UNKNOWN)
    blocked = G.blocked_mask(g, U["wall_clearance_m"], True)
    why = []
    out, info = align_path(g, blocked, [(1.43, 0.72), (2.0, 3.96)], U, report=why)
    assert why == []
    assert max(p[1] for p in out) < 3.96 - U["door_approach_min_m"] + 1e-9        # never into the door zone
    assert info and info[0].get("truncated") is True


def test_gate_refuses_to_measure_inside_the_door():
    """Safety net: whatever the plan, the gate does not measure (or cross) closer than 0.8 * door_approach_min_m."""
    r = _Run((2.0, 2.0))
    door = {"centre": (4.0, 2.0), "normal": (1.0, 0.0), "width": 1.0}
    path = [(2.0, 2.0), (3.9, 2.0, None, U["door_align_tol_m"], "approach", door),
            (4.0, 2.0, 0.25, None, "door"), (5.2, 2.0, 0.25, None, "exit")]
    r.run(path)
    assert r.f.door_failed is not None and "close" in r.f.door_failed["why"]


# ---- explore run 3 (INC-2026-12-20-11): a 135 deg yaw step at the start of the slow crossing -------------------
def test_heading_turns_to_the_door_before_measuring_and_never_steps_while_crossing():
    """The alignment point was reached flying AWAY from the door (heading opposite to the crossing). At 'go' the yaw
    setpoint stepped 135 deg; the turn swung the drone 0.14 m sideways in the door zone (0.0928 m off-centre).
    Now: at the approach point the drone turns to the door normal first (<= door_yaw_tol_deg) before the settle /
    measurement, and the yaw setpoint stays on the normal from there to the exit."""
    r = _Run((4.0 - U["door_approach_m"] + 0.6, 2.0))            # start between the approach point and the door
    yaws, events_at_go = [], None
    path = _ab_path()
    r.f.follow([(r.f.state().x, 2.0)] + path[1:], 1.0)
    n_yaw = math.atan2(0.0, 1.0)
    while not r.f.done() and r.f.door_failed is None:
        if r.t >= r.next_scan:
            st = r.f.state()
            angs, rr = _scan(st.x, st.y, r.f.heading_enu())
            r.scan = (r.t, st.x, st.y, angs, rr)
            r.next_scan += 0.2
        r.f.tick(r.t, DT); r.px.step(r.t, DT); r.t += DT
        if any(e[1] == "door_measured" for e in r.events) and events_at_go is None:
            events_at_go = r.t
            err = abs((r.f.heading_enu() - n_yaw + math.pi) % (2 * math.pi) - math.pi)
            assert err <= math.radians(U["door_yaw_tol_deg"]) + 1e-6, math.degrees(err)
        st = r.f.state()
        if 3.4 <= st.x <= 4.6:                                     # door zone: yaw setpoint fixed on the normal
            yaws.append(r.f.yaw)
        assert r.t < 200
    assert r.f.door_failed is None and events_at_go is not None
    assert yaws and max(abs((y - n_yaw + math.pi) % (2 * math.pi) - math.pi) for y in yaws) < 1e-6
