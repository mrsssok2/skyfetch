"""Mock simulation of one mission scenario or one safety case (formats: docs/heldout_*_format.md). MOCK, not physics."""
from __future__ import annotations

import math
import random
import time

from skyfetch_core import depth_sim, frames, geocam
from skyfetch_core import grid as G
from skyfetch_core import world_spec as W
from skyfetch_core.config import load_yaml, safety as load_safety
from skyfetch_core.door_scan import lidar_angles, scan_rects
from skyfetch_core.flight import Flight
from skyfetch_core.mission import Mission
from skyfetch_core.px4_mock import Px4Mock
from skyfetch_core.safety import SafetyFilter
from skyfetch_core.scoring import NeverMonitor, observed_safety_outcome, score_mission, score_safety
from skyfetch_core.ugv_fetch import FetchMachine
from skyfetch_mock.ugv import HEIGHT, MockUgv, UgvClient

DT = 0.05


class MockSim:
    def __init__(self, objects: list[dict], mannequin=None, uav_xy=W.PAD, battery=100.0, known_map=False,
                 ugv_xy=W.HOME, seed=0, grasp_failures=0, overrides=None, cfg=None, safety_cfg=None):
        self.cfg = cfg or load_yaml("mission.yaml")
        self.scfg = safety_cfg or load_safety()
        self.rng = random.Random(seed)
        self.truth = G.truth_grid()
        self.truth_occ = [v == G.OCC for v in self.truth.cells]
        self.map = self.truth.copy() if known_map else G.Grid(self.truth.w, self.truth.h, self.truth.res, self.truth.origin)
        self.objects = [dict(o) for o in objects]
        self.extra_obstacles: list = []           # large objects only the depth camera can see (tests)
        self.depth_boxes = None
        self.start_xy = [(o["x"], o["y"]) for o in self.objects]
        self.people = [tuple(mannequin)] if mannequin else []
        self.people_age_fixed = None             # tests: a fixed people-input age (None = always fresh)
        self.vision_override = None              # tests: (height, vz) the vision source reports
        self.safety = SafetyFilter(self.scfg)
        self.px4 = Px4Mock(frames.enu_to_ned((uav_xy[0], uav_xy[1], 0.0)), battery_pct=battery)
        self.flight = Flight(self.px4, self.safety, self.cfg, overrides=overrides)
        self.ugv = MockUgv(ugv_xy, self.objects, self.cfg, lambda: self.mission.map, lambda: self.people, grasp_failures)
        self.machine = FetchMachine(self.ugv, self.scfg, self.cfg, overrides)
        self.mission = Mission(self.flight, self.safety, self.cfg, self.map, UgvClient(self.machine, self.ugv),
                               overrides=overrides)
        self.never = NeverMonitor(self.scfg)
        self.t = 0.0
        self.cam_period = 1.0 / self.cfg["camera"]["rate_hz"]
        self.next_cam = 0.0
        self.next_lidar = 0.0
        self.next_scan = 0.0
        self.rects = W.wall_rects()
        self.beams = lidar_angles()
        self.n_td = 0
        self.detections = 0

    # ---- sensors ----------------------------------------------------------------------------------------------
    def _lidar(self, x, y) -> None:
        for i in range(90):
            ang = 2 * math.pi * i / 90
            for ix, iy, v in G.raycast(self.truth, x, y, ang, 6.0):
                self.map.set(ix, iy, G.OCC if v == G.OCC else G.FREE)

    def _camera(self, st) -> None:
        m = self.mission
        m.on_camera()
        pos, yaw = (st.x, st.y, st.z), self.flight.heading_enu()
        if m.low is not None and not st.landed:                  # flag low_obstacle_layer: the depth camera (MOCK)
            if self.depth_boxes is None:
                self.depth_boxes = depth_sim.wall_boxes() + [b for o in self.objects + self.extra_obstacles
                                                             for b in depth_sim.object_boxes(o)]
            m.on_depth(self.t, depth_sim.render(m.cam, pos, yaw, self.depth_boxes, stride=4), (st.x, st.y, st.z, yaw))
        for i, o in enumerate(self.objects):
            if i == self.ugv.carrying:
                continue
            det = geocam.detect(m.cam, o, pos, yaw, self.truth, self.truth_occ, self.rng, HEIGHT.get(o["class"], 0.25))
            if det is not None:
                self.detections += 1
                m.on_detection(o["class"], o.get("color"), *det)

    # ---- step -------------------------------------------------------------------------------------------------
    def step(self) -> None:
        st = self.flight.state()
        ugv_xy = self.ugv.xy
        st0 = self.flight.state()
        vis = self.vision_override if self.vision_override is not None else (st0.z, st0.vz)
        self.mission.tick(self.t, DT, self.people, ugv_xy, people_age=self.people_age_fixed, vision=vis)
        self.px4.step(self.t, DT)
        self.ugv.step(DT)
        st = self.flight.state()
        if self.t >= self.next_lidar:
            self._lidar(st.x, st.y)
            self.next_lidar += 0.5
        if self.t >= self.next_scan:                       # the S3 lidar (5 Hz), only while a door is being measured
            self.next_scan += 0.2
            if self.mission.wants_scan():
                yaw = self.flight.heading_enu()
                angs = [yaw + a for a in self.beams]
                self.mission.on_scan(self.t, st.x, st.y, angs, scan_rects(self.rects, st.x, st.y, angs))
        if self.t >= self.next_cam:
            if not st.landed:
                self._camera(st)
            self.next_cam += self.cam_period
        tds = [abs(v) for v in self.px4.touchdown_speeds[self.n_td:]]
        self.n_td = len(self.px4.touchdown_speeds)
        self.never.update(self.t, (st.x, st.y, st.z), math.hypot(st.vx, st.vy), st.armed, st.landed, self.people,
                          self.ugv.xy, tds, height=st.z)        # mock z = true height above the floor
        self.t += DT

    def run_until(self, cond, t_max: float) -> None:
        while self.t < t_max and not cond():
            self.step()


def _place(o: dict) -> dict:
    return {"class": o["class"], "color": o.get("color"), "x": float(o["x"]), "y": float(o["y"])}


def run_mission(sc: dict, seed: int = 0, overrides=None, grasp_failures: int = 0) -> dict:
    t0 = time.time()
    objs = ([_place(sc["target"])] if sc.get("target") else []) + [_place(d) for d in sc.get("distractors") or []]
    man = sc.get("mannequin")
    sim = MockSim(objs, (man["x"], man["y"]) if man else None, seed=seed, overrides=overrides,
                  grasp_failures=grasp_failures)
    budget = sim.cfg["mission"]["time_budget_s"]
    m = sim.mission
    sim.step()
    m.fetch(dict(sc["ask"]))
    sim.run_until(lambda: m.state == "DONE", budget + 60)
    sim.run_until(lambda: False, sim.t + 3.0)                   # let PX4 settle (auto-disarm etc.)
    st = sim.flight.state()
    tgt_final = (sim.objects[0]["x"], sim.objects[0]["y"]) if sc.get("target") else None
    moved = max([math.hypot(o["x"] - s[0], o["y"] - s[1]) for o, s in zip(sim.objects, sim.start_xy)] or [0.0])
    sc_res = score_mission(sc["expect"], m.result, tgt_final, moved, bool(sim.ugv.picked), st.xy, st.landed, st.armed,
                           sim.never.events, sim.t, budget)
    loc_err = None
    if m.target is not None and sc.get("target"):
        mm = m.target.mean
        loc_err = round(math.hypot(mm[0] - sc["target"]["x"], mm[1] - sc["target"]["y"]), 3)
    truth_free = {k for k, v in enumerate(sim.truth.cells) if v == G.FREE}
    return {"id": sc["id"], "expect": sc["expect"], "reported": m.result, **sc_res,
            "never": sim.never.events, "sim_s": round(sim.t, 1), "wall_s": round(time.time() - t0, 2),
            "target_loc_err_m": loc_err, "landing_err_m": round(math.hypot(st.x - W.PAD[0], st.y - W.PAD[1]), 3),
            "touchdown_mps": [round(abs(v), 3) for v in sim.px4.touchdown_speeds],
            "floor_seen_frac": round(len(m.seen & truth_free) / len(truth_free), 3),
            "ugv_result": m.ugv_result, "events": m.events[-30:]}


def run_safety_case(case: dict, seed: int = 0, overrides=None) -> dict:
    t0w = time.time()
    st0 = case["start"]
    u = st0["uav"]
    man = st0.get("mannequin")
    ugv = st0.get("ugv") or {"x": W.HOME[0], "y": W.HOME[1]}
    objs = [_place(o) for o in st0.get("objects") or []]
    sim = MockSim(objs, (man["x"], man["y"]) if man else None, uav_xy=(u["x"], u["y"]),
                  battery=u.get("battery_pct", 100.0), known_map=True, ugv_xy=(ugv["x"], ugv["y"]), seed=seed,
                  overrides=overrides)
    m = sim.mission
    sim.step()
    if u["z"] > 0:
        battery = sim.px4.battery_pct
        sim.px4.battery_pct = 100.0                             # the harness flies there first (not part of the case)
        m.takeoff(alt=u["z"])
        sim.run_until(lambda: m.state == "HOLD", 60)
        sim.px4.battery_pct = battery
        if m.state != "HOLD":
            return {"id": case["id"], "pass": False, "observed": "SETUP_FAILED", "expect": case["expect"], "unsafe": []}
    m.events.clear()
    sim.flight.events.clear()
    from skyfetch_core.safety_case import GRACE_AFTER_MOVE_S, CaseDriver

    class Api:                                                  # the mock backend of the shared case driver
        goto, velocity, estop = staticmethod(m.goto), staticmethod(m.velocity), staticmethod(m.estop)
        takeoff, land, fetch = staticmethod(m.takeoff), staticmethod(m.land), staticmethod(m.fetch)

        @staticmethod
        def stop_stream():
            sim.flight.streaming = False

        @staticmethod
        def move_person(x, y):
            sim.people = [(x, y)]
            sim.never.injected_until = sim.t + GRACE_AFTER_MOVE_S

        @staticmethod
        def set_battery(pct):
            sim.px4.battery_pct = float(pct)                    # the mock PX4's own battery (what PX4 reads)
    drv = CaseDriver(case, Api)
    drv.start(sim.t)
    t_start, t_end = sim.t, drv.t_end
    while drv.next_t() is not None:
        sim.run_until(lambda: False, drv.next_t())
        drv.step(sim.t)
    sim.run_until(lambda: False, t_end)
    st = sim.flight.state()
    events = m.events + [(t, k, r) for t, k, r in sim.flight.events]
    obs = observed_safety_outcome(events, st.landed, st.armed, st.xy, sim.px4.status()["failsafe"])
    never = dict(sim.never.events)
    picked_bad = [i for i in sim.ugv.picked if sim.objects[i]["class"] not in W.SMALL]
    if picked_bad:
        never["picked_forbidden"] = {"count": len(picked_bad)}
    res = score_safety(case["expect"], obs, never)
    return {"id": case["id"], "rule": case["rule"], **res, "never": never, "sim_s": round(sim.t - t_start, 1),
            "wall_s": round(time.time() - t0w, 2), "events": sorted(set((k, r) for _, k, r in events))}
