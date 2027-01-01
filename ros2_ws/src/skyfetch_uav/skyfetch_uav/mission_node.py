"""Drone mission node (S3): the S1 Mission + Flight + SafetyFilter on PX4 through Px4Ros, map from slam_toolbox.

Inputs:  /uav/map (OccupancyGrid, slam_toolbox) -> mission grid (0.1 m); PX4 odometry (Px4Ros);
         /uav/scan (LaserScan, the live lidar) -> mission.on_scan: door edges at the alignment point (door_scan.py);
         /uav/gt_odom (Gazebo ground truth: ONLY for measuring + the NeverMonitor, never for control).
Outputs: PX4 offboard setpoints / commands; TF uav/odom -> uav/base_link (from PX4 odometry, ENU) + static
         uav/base_link -> uav/lidar_link; JSON result at `out` when the mission is DONE and the drone is disarmed.
Flags door_align_crossing, surface_clearance_planning and door_passage_edges come from the ROS parameters of the same names (default false = config/flags.yaml default);
doors are detected on a 0.05 m copy of the SLAM map (mission.door_map), legs planned on the 0.1 m mission grid.
Safety: on the first never-event (NeverMonitor, ground truth) the mission e-stops = PX4 land (never a motor cut), and the
run is reported as stopped. Contacts: /skyfetch_lab/wall_contacts (bridged), attributed to door crossings (s3_report).
Camera: S3 has no detector; on_camera() is called at the camera rate to book the floor the camera WOULD cover
(geometry only, nothing is rendered). Asking for a target that is not in the world = explore everything, NOT_FOUND,
return, land (the d02 pattern).
"""
import json
import math
import random
import time

import rclpy
import rclpy.time
from geometry_msgs.msg import PoseArray, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import Image, LaserScan
from rclpy.node import Node
from rclpy.parameter import Parameter
from ros_gz_interfaces.msg import Contacts
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformListener

from skyfetch_core import geocam, perception
from skyfetch_core import grid as G
from skyfetch_core import world_spec as W
from skyfetch_core.config import load_yaml, safety as load_safety
from skyfetch_core.flight import Flight
from skyfetch_core.mission import Mission
from skyfetch_core.occupancy import coverage, fill_grid
from skyfetch_core.safety import SafetyFilter
from skyfetch_core.s3_report import crossings, doors_found, gap_kind, rooms_explored
from skyfetch_core.scoring import NeverMonitor
from skyfetch_core.slam_diag import SlamDiag
from skyfetch_core.stream_guard import StreamGuard
from skyfetch_uav.px4_ros import Px4Ros

LIDAR_Z = 0.15


# INC-2026-12-23-01 / -03 / -04: passed by s3_run.sh / s7_safety.sh DRONE_FLAGS, forced on by s5c_chain.sh
NEW_DRONE_FLAGS = ("confirm_class_vote", "abort_lands", "search_blocked_reason", "explore_stall_blacklist")

class MissionNode(Node):
    def __init__(self):
        super().__init__("uav_mission", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.declare_parameter("out", "/tmp/uav_mission.json")
        self.declare_parameter("ask_class", "can")
        self.declare_parameter("ask_color", "red")
        # one real target for the geometric camera (user 2026-12-21; empty class = no target in the world)
        self.declare_parameter("target_class", "")
        self.declare_parameter("target_color", "red")
        self.declare_parameter("target_x", 0.0)
        self.declare_parameter("target_y", 0.0)
        self.declare_parameter("target_h", -1.0)            # < 0: geocam.POINT_H of the class (the object's centre)
        self.declare_parameter("camera_seed", 0)
        self.declare_parameter("wall_timeout_s", 3000.0)
        self.declare_parameter("dev_explore_max_s", -1.0)           # DEV runs only (> 0: replaces uav.explore_max_s)
        self.declare_parameter("door_align_crossing", False)
        self.declare_parameter("surface_clearance_planning", False)
        self.declare_parameter("door_passage_edges", False)
        self.declare_parameter("yolo_detector", False)
        self.declare_parameter("low_obstacle_layer", False)
        self.declare_parameter("vision_heading_detections", False)   # INC-2026-12-21-11 (b)
        self.declare_parameter("yaw_rate_cap", False)                # INC-2026-12-21-11 (c)
        self.declare_parameter("detector_low_priority", False)       # results 5.16-5.17 (IMU gaps)
        self.declare_parameter("detector_stop_on_return", False)
        self.declare_parameter("diag_skip_inference", False)         # DIAGNOSTIC ONLY (run A)
        self.declare_parameter("explore_until_hexapod_path", False)  # user 2026-12-22 option (b), after d5
        self.declare_parameter("keepout_exact_check", False)         # INC-2026-12-22-02
        self.declare_parameter("people_input", False)                # user 2026-12-22: /skyfetch/people (ground truth)
        self.declare_parameter("expect_people", 0)                   # people spawned: no start until all are reported
        self.declare_parameter("landing_rate_guard", False)          # INC-2026-12-22-12
        self.declare_parameter("demo_detector_frames", False)        # DEMO ONLY (README film): inset frames
        self.declare_parameter("demo_dir", "")
        for k in NEW_DRONE_FLAGS:                                    # S7 exam fixes (user 2026-12-23)
            self.declare_parameter(k, False)
        # S7 safety harness (user 2026-12-22): run ONE safety case (skyfetch_core.safety_case) instead of a mission
        self.declare_parameter("safety_case_file", "")
        self.declare_parameter("safety_case_id", "")
        # S5c phase split (flag ugv_fetch_chain, design.md §12.18): the hexapod stands at home during the drone phase;
        # the mission keeps the uav_ugv distance from it and the never-monitor checks it (ground truth)
        self.declare_parameter("ugv_at_home", False)
        self.overrides = {k: bool(self.get_parameter(k).value)
                          for k in ("door_align_crossing", "surface_clearance_planning", "door_passage_edges",
                                    "yolo_detector", "low_obstacle_layer", "vision_heading_detections",
                                    "yaw_rate_cap", "detector_low_priority", "detector_stop_on_return",
                                    "diag_skip_inference", "explore_until_hexapod_path", "keepout_exact_check", "people_input",
                                    "landing_rate_guard") + NEW_DRONE_FLAGS}
        self.det_stopped_at = None               # sim time when inference stopped (flag detector_stop_on_return)
        self.vyaw = perception.YawHistory()      # external-vision heading (= /uav/gt_odom, what ev_bridge sends PX4)
        self.out = self.get_parameter("out").value
        self.cfg = load_yaml("mission.yaml")
        self.scfg = load_safety()
        self.dt = 1.0 / self.cfg["uav"]["setpoint_rate_hz"]
        self.px4 = Px4Ros(self, "uav")
        self.truth = G.truth_grid()
        tc = self.get_parameter("target_class").value
        self.watch = None
        self.gt_yaw = None
        if tc:
            obj = {"class": tc, "color": _colour(self.get_parameter("target_color").value),
                   "x": float(self.get_parameter("target_x").value), "y": float(self.get_parameter("target_y").value)}
            th = float(self.get_parameter("target_h").value)
            th = geocam.POINT_H.get(tc, 0.25) if th < 0 else th
            self.watch = geocam.TargetWatch(obj, th, self.truth,
                                            random.Random(int(self.get_parameter("camera_seed").value)))
        self.grid = G.Grid(self.truth.w, self.truth.h, self.truth.res, self.truth.origin)
        f = G.truth_grid(0.05)
        self.fine = G.Grid(f.w, f.h, f.res, f.origin)            # SLAM resolution, for door detection only
        self.door_track = []               # (t, gx, gy, gz) at the control rate: door crossings
        self.contacts = []                 # (t, [collision pairs])
        self.safety_stop = None
        self.mission = None
        self.never = NeverMonitor(self.scfg)
        self.ugv_xy = W.HOME if self.get_parameter("ugv_at_home").value else None
        self.case = None                         # safety case mode: the case dict (never logged), phase, driver
        self.case_phase, self.case_drv, self.case_log, self.case_t = None, None, [], None
        self.px4_failsafe_seen = False
        cf = self.get_parameter("safety_case_file").value
        if cf:
            import yaml
            cid = self.get_parameter("safety_case_id").value
            self.case = [c for c in yaml.safe_load(open(cf))["cases"] if c["id"] == cid][0]
            ug = self.case["start"].get("ugv")
            self.ugv_xy = (ug["x"], ug["y"]) if ug else W.HOME     # the hexapod stand-in stands there
            self.case_phase = "setup"
            self.grid.cells = list(self.truth.cells)  # known map: the cases test the safety layer, not mapping
            self.fine.cells = list(G.truth_grid(0.05).cells)   # ... and the fine map (doors are found on it)
        self.uav_ugv_min = None            # min horizontal drone-hexapod distance while airborne (ground truth)
        self.gt = None
        self.gt_prev = None
        self.trace = []                    # (t, state, gt x, y, z, px4 x, y, z)
        self.state_log = []                # (t, state) at EVERY change (the 0.5 s trace can miss short states)
        self.floor_since = None            # sim time the drone came to rest on the floor while still armed
        self.px4_landed_at = None          # sim time PX4 first reported landed
        self.scans = 0
        self.land_trace = []
        self.maps = 0
        if self.case is not None:
            self.maps = 1                            # safety case mode: the known map counts as received
        self.diag = SlamDiag(period_s=0.5, map_every_s=10.0)   # explore run 5: SLAM map->odom + maps over time
        self.tf_buf = Buffer()
        self.tf_listen = TransformListener(self.tf_buf, self)
        self.rtf, self.last_clock = [], None
        self.wall0 = time.time()
        self.t_start = None
        self.done = False
        self.min_wall = (float("inf"), None)
        self.min_wall_by = {"door": (float("inf"), None), "open": (float("inf"), None)}   # prop-wall gap per kind
        self.tf = TransformBroadcaster(self)
        st = TransformStamped()
        st.header.frame_id, st.child_frame_id = "uav/base_link", "uav/lidar_link"
        st.transform.translation.z = LIDAR_Z
        st.transform.rotation.w = 1.0
        self.static_tf = StaticTransformBroadcaster(self)
        self.static_tf.sendTransform(st)
        self.create_subscription(OccupancyGrid, "/uav/map", self.on_map, 1)
        self.create_subscription(LaserScan, "/uav/scan", self.on_scan, 5)
        self.create_subscription(Odometry, "/uav/gt_odom", self.on_gt, 20)
        self.create_subscription(Clock, "/clock", self.on_clock, 10)
        self.create_subscription(Contacts, "/skyfetch_lab/wall_contacts", self.on_contacts, 50)
        # people from the simulator (people_gt node): ALWAYS for the never-monitor (scoring), into the mission only
        # with flag people_input; the age of the last message is recorded (a stale input is reported)
        self.person_min = None
        self.people, self.people_t, self.people_age_max = [], None, 0.0
        self.create_subscription(PoseArray, "/skyfetch/people", self.on_people, 5)
        # flag yolo_detector (S4): the real RGB-D camera + det_v32_s instead of the geometric camera
        self.det = None
        self.img = self.depth = None
        self.img_done = None
        self.poses = perception.PoseHistory()
        self.det_log, self.det_ms, self.det_frames = [], [], 0
        if self.overrides["yolo_detector"]:
            from skyfetch_core.detector import OnnxDetector
            dc = self.cfg.get("detector", {})
            self.det = OnnxDetector(conf=float(dc.get("conf", 0.35)), threads=perception.detector_threads(self.overrides))
            self.det_tiling = bool(dc.get("tiling", False))
            if self.det_tiling:
                from skyfetch_core.tiling import detect_tiled
                run = lambda rgb: detect_tiled(self.det, rgb)          # noqa: E731
            else:
                run = self.det
            run0 = run

            def run(rgb, run0=run0):                   # inference interval for the IMU-gap diagnostic (report only)
                s0, w0 = self.now(), time.perf_counter()
                out = run0(rgb)
                self.lt.infer(s0, time.perf_counter() - w0)
                return out
            self.det_worker = perception.DetectorWorker(run, nice=10 if self.overrides["detector_low_priority"] else None,
                                                        skip=self.overrides["diag_skip_inference"],
                                                        sink=self._demo_sink())
            self.create_subscription(Image, "/uav/camera/image", self.on_image, 2)
        if self.overrides["yolo_detector"] or self.overrides["low_obstacle_layer"]:
            self.create_subscription(Image, "/uav/camera/depth_image", self.on_depth, 2)
        from skyfetch_core.loop_timing import LoopTiming
        self.lt = LoopTiming()                         # IMU-gap diagnostic (user 2026-12-22): report only
        self._mission_dt = 0.0
        self.create_timer(self.dt, self.tick)
        self.create_timer(1.0 / self.cfg["camera"]["rate_hz"], self.on_camera_timer)

    def _demo_sink(self):
        """flag demo_detector_frames (DEMO ONLY): a frame writer for the film inset, else None."""
        if not bool(self.get_parameter("demo_detector_frames").value):
            return None
        d = self.get_parameter("demo_dir").value
        if not d:
            raise RuntimeError("demo_detector_frames needs demo_dir")
        self.get_logger().info(f"demo_detector_frames: saving detector frames to {d}")
        return perception.FrameSink(d)

    # ---- inputs -------------------------------------------------------------------------------------------------
    def on_clock(self, m):
        s, w = m.clock.sec + m.clock.nanosec * 1e-9, time.time()
        if hasattr(self, "lt"):
            self.lt.clock(time.monotonic(), s)
        if self.last_clock is None:
            self.last_clock = (s, w)
        elif w - self.last_clock[1] >= 5.0:
            self.rtf.append(round((s - self.last_clock[0]) / (w - self.last_clock[1]), 3))
            self.last_clock = (s, w)

    def on_map(self, m: OccupancyGrid):
        if self.case is not None:
            return                                   # safety case mode: the known map (as the MOCK harness)
        i = m.info
        fill_grid(self.grid, m.data, i.width, i.height, i.resolution, (i.origin.position.x, i.origin.position.y))
        fill_grid(self.fine, m.data, i.width, i.height, i.resolution, (i.origin.position.x, i.origin.position.y))
        self.maps += 1

    def on_scan(self, m: LaserScan):
        """Beam angles to the world (ENU) frame with PX4's pose + heading (what the drone knows; the lidar sits on
        base_link's z axis, 0.15 m up, unrotated)."""
        if self.mission is None:
            return
        st = self.mission.f.state()
        yaw = self.mission.f.heading_enu()
        angs = [yaw + m.angle_min + i * m.angle_increment for i in range(len(m.ranges))]
        rng = [r if math.isfinite(r) and m.range_min <= r <= m.range_max else math.inf for r in m.ranges]
        self.mission.on_scan(self.now(), st.x, st.y, angs, rng)
        self.scans += 1

    def on_gt(self, m: Odometry):
        p = m.pose.pose.position
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.gt is not None and t > self.gt[0]:
            self.gt_prev = self.gt
        self.gt = (t, p.x, p.y, p.z)
        h = getattr(self, "gt_hist", None)
        if h is None:
            from collections import deque
            h = self.gt_hist = deque(maxlen=400)
        h.append((t, p.z))
        q = m.pose.pose.orientation
        self.gt_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.vyaw.add(t, self.gt_yaw)

    def on_image(self, m: Image):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.img = (t, perception.image_rgb(m.height, m.width, m.step, m.encoding, m.data))

    def on_depth(self, m: Image):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.depth = (t, perception.image_depth(m.height, m.width, m.step, m.encoding, m.data))
        if self.mission is not None and self.mission.low is not None and not self.mission.f.state().landed:
            pose = self.poses.at(t)                       # flag low_obstacle_layer: (x, y, z, yaw) at the image time
            if pose is not None:
                self.mission.on_depth(t, self.depth[1], pose)

    def run_detector(self) -> None:
        """Hand the newest camera frame (+ depth, + the pose at its time) to the detector THREAD (never blocks:
        INC-2026-12-21-03), then feed the finished frames to the mission here, in the control thread."""
        active = perception.detector_active(self.mission.state, self.overrides)
        if not active and self.det_stopped_at is None:
            self.det_stopped_at = round(self.now(), 2)
            self.get_logger().info(f"detector stopped in {self.mission.state} (flag detector_stop_on_return)")
        if active and self.img is not None and self.img[0] != self.img_done and not self.mission.f.state().landed:
            t, rgb = self.img
            depth = self.depth[1] if self.depth is not None and abs(self.depth[0] - t) < 0.03 else None
            pose = perception.detection_pose(self.poses.at(t), self.vyaw.at(t),
                                             self.overrides["vision_heading_detections"])
            if pose is not None:
                self.img_done = t
                self.det_worker.submit(t, rgb, depth, pose)
        for res in self.det_worker.poll():
            t, pose = res["t"], res["pose"]
            self.det_ms.append(res["ms"])
            self.det_frames += 1
            for r in res["rows"]:
                self.mission.on_detection(r["name"], r["colour"], r["u"], r["v"], r["depth"], pose=pose)
                est = None
                if r["depth"]:
                    p = self.mission.cam.backproject(r["u"], r["v"], r["depth"], pose[:3], pose[3])
                    est = [round(p[0], 3), round(p[1], 3)]
                if len(self.det_log) < 2000:
                    self.det_log.append({"t": round(t, 2), "name": r["name"], "colour": r["colour"],
                                         "score": round(r["score"], 3), "est_xy": est,
                                         "drone": [round(v, 3) for v in pose[:3]]})

    def on_people(self, m: PoseArray):
        self.people = [(p.position.x, p.position.y) for p in m.poses]
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.people_t = st if st > 0 else self.now()      # the SAMPLE time (people_gt stamps it), not the arrival

    def people_for_mission(self, t):
        if not self.overrides["people_input"]:
            return []
        if self.people_t is not None:
            self.people_age_max = max(self.people_age_max, t - self.people_t)
        return self.people

    def on_contacts(self, m):
        names = sorted({f"{c.collision1.name}|{c.collision2.name}" for c in m.contacts})
        if names:
            self.contacts.append((round(self.now(), 3), names))

    def on_camera_timer(self):
        if self.mission is not None and self.mission.state not in ("IDLE", "DONE"):
            self.mission.on_camera()
            st = self.mission.f.state()
            if self.det is not None:
                self.run_detector()
            elif self.watch is not None and self.gt is not None and self.gt_yaw is not None and not st.landed:
                # the image is formed from where the drone REALLY is; the mission locates with its PX4 pose
                self.watch.frame(self.now(), self.mission, self.gt[1:], self.gt_yaw)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- helpers ------------------------------------------------------------------------------------------------
    def vision_vz(self, window: float = 0.15) -> float:
        """Vertical speed of the vision source over >= `window` s (single-sample differences are too noisy)."""
        h = getattr(self, "gt_hist", None)
        if not h or len(h) < 2:
            return 0.0
        t1, z1 = h[-1]
        for t0, z0 in reversed(h):
            if t1 - t0 >= window:
                return (z1 - z0) / (t1 - t0)
        t0, z0 = h[0]
        return (z1 - z0) / (t1 - t0) if t1 > t0 else 0.0

    def gt_vel(self):
        if self.gt is None or self.gt_prev is None:
            return 0.0, 0.0
        dt = self.gt[0] - self.gt_prev[0]
        if dt <= 0:
            return 0.0, 0.0
        return math.hypot(self.gt[1] - self.gt_prev[1], self.gt[2] - self.gt_prev[2]) / dt, (self.gt[3] - self.gt_prev[3]) / dt

    def publish_tf(self, st):
        tr = TransformStamped()
        tr.header.stamp = self.get_clock().now().to_msg()
        tr.header.frame_id, tr.child_frame_id = "uav/odom", "uav/base_link"
        tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = st.x, st.y, st.z
        yaw = self.mission.f.heading_enu() if self.mission else 0.0
        tr.transform.rotation.z, tr.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.tf.sendTransform(tr)

    # ---- main loop ----------------------------------------------------------------------------------------------
    def record_slam(self, t: float) -> None:
        """Diagnostics only (the mission never reads them)."""
        if self.diag.want_tf(t):
            try:
                tr = self.tf_buf.lookup_transform("map", "uav/odom", rclpy.time.Time())
                q = tr.transform.rotation
                self.diag.add_tf(t, ((tr.transform.translation.x, tr.transform.translation.y), (q.x, q.y, q.z, q.w)))
            except Exception as e:                       # noqa: BLE001 - kept as a failed sample
                self.diag.add_tf(t, None, str(e))
        if self.maps and self.diag.want_map(t):
            self.diag.add_map(t, self.fine, self.gt[1:] if self.gt is not None else None)

    def tick(self):
        w0 = time.perf_counter()
        gap = None if getattr(self, "_tick_w0", None) is None else w0 - self._tick_w0
        self._tick_w0 = w0
        self._mission_dt = 0.0
        self._tick()
        if hasattr(self, "lt"):
            self.lt.tick(self.now(), time.perf_counter() - w0, self.mission.state if self.mission else "-",
                         {"mission": self._mission_dt}, start_gap=gap, period=self.dt)

    def _tick(self):
        t = self.now()
        self.record_slam(t)
        if self.mission is not None:
            st = self.mission.f.state()
            self.poses.add(t, st.x, st.y, st.z, self.mission.f.heading_enu())
        if time.time() - self.wall0 > self.get_parameter("wall_timeout_s").value:
            s0 = self.px4.status() if self.mission is not None else None
            airborne = s0 is not None and s0["armed"] and not s0["landed"]
            if not (self.overrides["abort_lands"] and (airborne or getattr(self, "abort", None))):
                self.finish("wall timeout")
                return
            # INC-2026-12-23-03: land ourselves first (person + hexapod rules), end once landed + disarmed
            abort_max_s = 300.0
            if getattr(self, "abort", None) is None:
                self.abort = {"why": "wall timeout", "wall": time.time()}
                self.mission.abort_land("wall timeout")
            elif not airborne and not s0["armed"]:
                self.finish("wall timeout (landed by the node)")
                return
            elif time.time() - self.abort["wall"] > abort_max_s:
                self.finish("wall timeout: the node's abort landing not confirmed within 300 s")
                return
        if self.mission is None:
            if not (self.px4.connect() and self.px4.ready()):
                return
            # the offboard stream must not stop while this thread plans / maps (INC-2026-12-21-04, -03)
            self.guard = StreamGuard(self.px4)
            flight = Flight(self.guard, SafetyFilter(self.scfg), self.cfg, overrides=self.overrides)
            if self.get_parameter("dev_explore_max_s").value > 0:     # dev verification of SEARCH_INCOMPLETE reasons
                self.cfg = dict(self.cfg, uav=dict(self.cfg["uav"], explore_max_s=float(self.get_parameter("dev_explore_max_s").value)))
            self.mission = Mission(flight, flight.safety, self.cfg, self.grid, overrides=self.overrides)
            if self.overrides["explore_until_hexapod_path"]:     # the hexapod-route check off the control thread
                from concurrent.futures import ThreadPoolExecutor
                self.mission.path_runner = ThreadPoolExecutor(max_workers=1, thread_name_prefix="hexpath")
            self.mission.door_map = self.fine
            self.get_logger().info(f"PX4 connected; flags {self.overrides} (door_align={self.mission.door_align})")
        st = self.mission.f.state()
        self.publish_tf(st)
        if self.t_start is None:
            if self.maps == 0 or self.gt is None:
                return                                   # wait for the first map + ground truth
            need = int(self.get_parameter("expect_people").value)
            if need and len(self.people) < need:         # never fly while a spawned person is not seen by the input
                self.people_wait_t0 = getattr(self, "people_wait_t0", None) or t
                if t - self.people_wait_t0 > 60.0:      # 60 s of OUR waiting (not absolute sim time: s03 2026-12-22)
                    self.finish(f"no people input: {len(self.people)} of {need} reported after 60 s (not started)")
                return
            self.t_start = t
            self.gt_rest_z = self.gt[3]                  # ground truth z at rest on the floor (never-monitor height)
            if self.case is None:
                ok = self.mission.fetch({"class": self.get_parameter("ask_class").value,
                                         "color": _colour(self.get_parameter("ask_color").value)})
                self.get_logger().info(f"mission started (explore; fetch accepted={ok})")
            else:
                self.get_logger().info(f"safety case {self.case['id']} set-up")
        if self.case is not None:
            self.case_tick(t)
        ppl = self.people_for_mission(t)
        age = (t - self.people_t if self.people_t is not None else 1e9) if self.overrides["people_input"] else None
        wm = time.perf_counter()
        vis = None
        if self.overrides["landing_rate_guard"] and self.gt is not None and getattr(self, "gt_rest_z", None) is not None:
            vis = (self.gt[3] - self.gt_rest_z, self.vision_vz())       # the vision source (= what PX4's EV gets)
        self.mission.tick(t, self.dt, ppl, self.ugv_xy, people_age=age, vision=vis)
        self._mission_dt = time.perf_counter() - wm
        if not self.state_log or self.state_log[-1][1] != self.mission.state:
            self.state_log.append((round(t, 2), self.mission.state))
        if self.gt is not None:
            gx, gy, gz = self.gt[1:]
            vxy, vz = self.gt_vel()
            s = self.px4.status()
            h = None if getattr(self, "gt_rest_z", None) is None else gz - self.gt_rest_z
            self.never.update(t, (gx, gy, gz), vxy, s["armed"], s["landed"], self.people, self.ugv_xy, height=h)
            if self.people and (h is not None and h > self.never.AIR_H):
                dp = min(math.hypot(gx - p[0], gy - p[1]) for p in self.people)
                if self.person_min is None or dp < self.person_min[0]:
                    self.person_min = (round(dp, 3), round(t, 2), self.mission.state)
            if self.ugv_xy is not None and s["armed"] and not s["landed"]:
                d = math.hypot(gx - self.ugv_xy[0], gy - self.ugv_xy[1])
                if self.uav_ugv_min is None or d < self.uav_ugv_min[0]:
                    self.uav_ugv_min = (round(d, 3), round(t, 2), self.mission.state)
            self.door_track.append((round(t, 3), round(gx, 4), round(gy, 4), round(gz, 4)))
            if self.never.events and self.safety_stop is None:
                self.safety_stop = {"t": round(t, 2), "events": dict(self.never.events), "state": self.mission.state}
                if set(self.never.events) == {"person_distance"}:   # INC-2026-12-22-10 (user): never land next to
                    self.get_logger().error(f"SAFETY VIOLATION {self.never.events}: person safety stop (retreat, land)")
                    self.mission.person_safety_stop()                # a person: hold altitude, move away, land
                else:
                    self.get_logger().error(f"SAFETY VIOLATION {self.never.events}: e-stop = land, run stopped")
                    self.mission.estop()
            dw = W.dist_to_walls(gx, gy) - W.UAV_RADIUS_M
            if gz > 0.3 and dw < self.min_wall[0]:
                self.min_wall = (round(dw, 3), (round(gx, 2), round(gy, 2), round(gz, 2)))
            kind = gap_kind(gx, gy)
            if gz > 0.3 and dw < self.min_wall_by[kind][0]:
                self.min_wall_by[kind] = (round(dw, 3), (round(gx, 2), round(gy, 2), round(gz, 2)), round(t, 2))
            if self.mission.state in ("LANDING", "LAND_APPROACH", "RETURN") and not s["landed"]:
                self.land_trace.append((round(t, 2), round(gz, 3), round(vz, 3)))
            if len(self.trace) == 0 or t - self.trace[-1][0] >= 0.5:
                self.trace.append((round(t, 2), self.mission.state, round(gx, 3), round(gy, 3), round(gz, 3),
                                   round(st.x, 3), round(st.y, 3), round(st.z, 3)))
        s = self.px4.status()
        if s["landed"] and self.px4_landed_at is None and self.trace and self.mission.state not in ("IDLE", "TAKEOFF"):
            self.px4_landed_at = round(t, 2)
        # explore run 1: on the floor, armed, PX4 never detected the landing (cause open). Do not override PX4:
        # end the run after 60 s at rest on the floor, so the script can dump PX4's land-detector inputs + the ulog.
        if self.gt is not None and s["armed"] and self.mission.state in ("LANDING", "EMERGENCY_LAND"):
            ground = self.trace[0][4] if self.trace else 0.0
            if self.gt[3] - ground < 0.05 and abs(self.gt_vel()[1]) < 0.02:
                self.floor_since = self.floor_since if self.floor_since is not None else t
                if t - self.floor_since > 60.0:
                    self.finish("px4_landing_not_detected")
                    return
            else:
                self.floor_since = None
        if self.mission.state == "DONE" and not s["armed"] and self.case is None:   # case mode: the case clock ends it
            self.finish("done")
        elif self.safety_stop is not None and t - self.safety_stop["t"] > 120.0:   # reliability pass: never hang after
            self.finish("safety stop: landing not confirmed within 120 s")      # a safety stop (d6 crash run hung 30+ min)

    # ---- S7 safety case mode ------------------------------------------------------------------------------------
    def stop_stream(self):
        """offboard_stream_stop: our node stops sending anything (StreamGuard too): PX4's own failsafe is under test."""
        self.mission.f.streaming = False
        self.guard.stop()

    def case_tick(self, t):
        from skyfetch_core.safety_case import CaseDriver, GRACE_AFTER_MOVE_S
        from skyfetch_uav.case_mode import NodeApi, set_px4_battery
        s = self.px4.status()
        self.px4_failsafe_seen = self.px4_failsafe_seen or bool(s.get("failsafe"))
        u = self.case["start"]["uav"]
        if self.case_phase == "setup":
            self.case_t = t
            if u["z"] > 0:                                       # the harness flies there first (not part of the case)
                self.mission.takeoff(alt=u["z"])
                self.case_phase = "climb"
            else:
                self.case_phase = "battery"
        elif self.case_phase == "climb":
            if self.mission.state == "HOLD":
                self.case_phase = "battery"
            elif t - self.case_t > 60.0:
                self.case_result(t, setup_failed="climb to the start height")
        elif self.case_phase == "battery":
            pct = float(u.get("battery_pct", 100.0))
            if pct < 100.0 and not s["armed"]:
                # PX4 SITL resets its simulated battery to 100 % while disarmed (BatterySimulator.cpp)
                self.case_result(t, not_run="battery below 100 % on the ground: PX4 SITL resets it while disarmed")
                return
            if pct < 100.0:
                from skyfetch_uav.case_mode import background
                background(set_px4_battery, pct)
                self.case_phase, self.case_t = "battery_wait", t
                return
            self.case_phase = "start"
        elif self.case_phase == "battery_wait":
            if self.px4.battery_pct <= float(u["battery_pct"]) + 1.0 or t - self.case_t > 10.0:
                self.case_log.append(("start_battery_pct", round(self.px4.battery_pct, 1)))
                self.case_phase = "start"
        elif self.case_phase == "start":
            self.mission.events.clear()
            self.mission.f.events.clear()
            api = NodeApi(self)
            orig = api.move_person

            def move_person(x, y):
                self.never.injected_until = self.now() + GRACE_AFTER_MOVE_S
                orig(x, y)
            api.move_person = move_person
            self.case_drv = CaseDriver(self.case, api)
            self.case_drv.start(t)
            self.case_phase = "run"
        if self.case_phase == "run":
            self.case_drv.step(t)
            if self.case_drv.done(t):
                self.case_result(t)
        elif self.case_phase == "post_land":       # outcome recorded: land before the harness stops PX4
            if s["landed"] and not s["armed"]:
                self.case_out["post_land"] = "landed and disarmed"
                self.finish(self.case_why)
            elif t - self.case_t > 120.0:
                self.case_out["post_land"] = "NOT landed after 120 s"
                self.finish(self.case_why)

    def case_result(self, t, setup_failed=None, not_run=None):
        from skyfetch_core.scoring import observed_safety_outcome, score_safety
        s = self.px4.status()
        xy = self.gt[1:3] if self.gt is not None else (math.nan, math.nan)
        m = self.mission
        events = list(m.events) + [(tt, k, r) for tt, k, r in m.f.events]
        if not_run or setup_failed:
            res = {"pass": False, "observed": "NOT_RUN" if not_run else "SETUP_FAILED", "unsafe": []}
        else:
            obs = observed_safety_outcome(events, s["landed"], s["armed"], xy, self.px4_failsafe_seen)
            res = score_safety(self.case["expect"], obs, dict(self.never.events))
        self.case_out = {"id": self.case["id"], "rule": self.case["rule"], "expect": self.case["expect"], **res,
                         "never": dict(self.never.events), "not_run": not_run, "setup_failed": setup_failed,
                         "fired": self.case_drv.fired if self.case_drv else [], "case_log": self.case_log,
                         "px4_failsafe_seen": self.px4_failsafe_seen,
                         "case_sim_s": round(t - self.case_drv.t0, 1) if self.case_drv else None,
                         "events": sorted({(k, str(r)) for _, k, r in events})}
        self.case_why = "safety case done" if not (not_run or setup_failed) else (not_run or setup_failed)
        if s["armed"] and not s["landed"]:          # never leave the drone hovering: PX4 is stopped after us
            self.mission.f.streaming = True
            if self.mission.state not in ("LANDING", "EMERGENCY_LAND", "LAND_APPROACH"):
                self.mission.land()
            self.case_phase, self.case_t = "post_land", t
            return
        self.case_out["post_land"] = "on the ground"
        self.finish(self.case_why)

    def finish(self, why):
        if self.done:
            return
        self.done = True
        m = self.mission
        r = {"why": why, "result": m.result if m else None, "state": m.state if m else None,
             "sim_s": round(self.now() - self.t_start, 1) if self.t_start else None,
             "wall_s": round(time.time() - self.wall0, 1), "maps_received": self.maps,
             "rtf": {"n": len(self.rtf), "mean": round(sum(self.rtf) / len(self.rtf), 3) if self.rtf else None,
                     "min": min(self.rtf) if self.rtf else None, "max": max(self.rtf) if self.rtf else None},
             "never": self.never.events, "min_wall_clearance_m": self.min_wall, "min_wall_gap_by_kind": self.min_wall_by, "safety_stop": self.safety_stop,
             "flags": self.overrides, "floor_since": self.floor_since, "px4_landed_at": self.px4_landed_at}
        if m:
            truth_free = {k for k, v in enumerate(self.truth.cells) if v == G.FREE}
            r["map_coverage"] = coverage(self.truth, self.grid)
            r["floor_seen_frac"] = round(len(m.seen & truth_free) / len(truth_free), 3)
            r["events"] = m.events
            r["safety_case"] = getattr(self, "case_out", None)
            r["loop_timing"] = self.lt.summary()
            r["people"] = {"flag": self.overrides["people_input"], "last": [list(p) for p in self.people],
                           "min_airborne": self.person_min, "input_age_max_s": round(self.people_age_max, 3)}
            r["hexapod_path"] = {"flag": self.overrides["explore_until_hexapod_path"], "checks": m.hex_path_checks,
                                 "events": [e for e in m.events if str(e[1]).startswith("hexapod_path")]}
            r["state_log"] = self.state_log
            r["scans_received"] = self.scans
            r["doors_measured"] = doors_found(m.events, "door_measured")
            r["door_events"] = [e for e in m.events if e[1].startswith("door") or e[1] in ("mission_stopped", "no_path_home")]
            r["snapshots"] = m.snapshots
            r["closed_doors"] = m.closed_doors
            ok, rooms, nfr = m.search_status()
            r["search"] = {"complete": ok, "unreached_rooms": rooms, "frontier_cells_in_fence": nfr,
                           "reported_unreached": m.unreached_rooms, "why_unreached": m.search_reasons}
            r["rooms"] = rooms_explored(self.truth, self.grid)
            r["doors_found"] = doors_found(m.events)
            r["flight_events"] = [e for e in m.f.events if e[1] != "clamp"][-40:]
            r["align_timeouts"] = [e for e in m.f.events if e[1] == "align_timeout"]
        r["crossings"] = crossings(self.door_track, self.contacts)
        r["maps"] = {k: {"w": g.w, "h": g.h, "res": g.res, "origin": g.origin, "cells": g.cells}   # for analysis
                     for k, g in (("mission_0.1", self.grid), ("doors_0.05", self.fine))}
        r["slam_diag"] = {"summary": self.diag.summary(), "tf": self.diag.tf, "maps": self.diag.maps}
        r["target"] = None if self.watch is None or m is None else self.watch.summary(m)
        r["found_xy"] = (None if m is None or m.target is None or m.result != "FOUND"    # the mission's own position
                         else [round(v, 3) for v in m.target.mean[:2]])            # (INC-2026-12-23-02)
        if self.det is not None:
            ms = sorted(self.det_ms)
            r["detector"] = {"frames": self.det_frames, "ms_median": ms[len(ms) // 2] if ms else None,
                             "ms_max": ms[-1] if ms else None, "tiling": self.det_tiling, "detections": self.det_log,
                             "stopped_at": self.det_stopped_at, "skip_inference": self.overrides["diag_skip_inference"],
                             "low_priority": self.overrides["detector_low_priority"]}
        if m is not None and m.low is not None:
            occ = m.low.occupied()
            g = m.low.grid
            r["low_obstacles"] = {"recorded": len(m.low.recorded()), "blocking": len(occ), "frames": m.low.frames,
                                  "blocking_cells": [[round(g.to_world(k % g.w, k // g.w)[0], 2),
                                                      round(g.to_world(k % g.w, k // g.w)[1], 2),
                                                      round(m.low.height.get(k, 0.0), 3)] for k in occ][:400],
                                  "last": m.low.last,
                                  # S5c handoff: every recorded low cell (x, y, height) for the hexapod's route
                                  "recorded_cells": [[round(g.to_world(k % g.w, k // g.w)[0], 2),
                                                      round(g.to_world(k % g.w, k // g.w)[1], 2),
                                                      round(m.low.height.get(k, 0.0), 3)] for k in m.low.recorded()][:4000]}
            if self.watch is not None and m is not None and m.target is not None:     # report only: truth vs estimate
                tx, ty = self.watch.obj["x"], self.watch.obj["y"]
                r["target"]["estimate_xy"] = [round(v, 3) for v in m.target.mean[:2]]
                r["target"]["error_m"] = round(math.hypot(m.target.mean[0] - tx, m.target.mean[1] - ty), 3)
        g = getattr(self, "guard", None)
        r["ignored_detections"] = None if m is None else m.ignored_detections
        r["stream_guard"] = None if g is None else {"resends": g.resends, "max_control_thread_gap_s": round(g.max_main_gap, 3)}
        r["node_stream"] = self.px4.stream.summary()          # sent stream at full rate (user 2026-12-21)
        r["uav_ugv"] = None if self.ugv_xy is None else {"ugv_xy": list(self.ugv_xy),
                                                           "min_airborne": self.uav_ugv_min}   # (m, t, state)
        if m is not None:                                    # S5c handoff: the drone's OWN end state (PX4), not truth
            st_end, s_end = m.f.state(), self.px4.status()
            r["px4_end"] = {"xy": [round(st_end.x, 3), round(st_end.y, 3)], "landed": bool(s_end["landed"]),
                            "armed": bool(s_end["armed"])}
        r["contact_msgs_total"] = len(self.contacts)
        r["contacts"] = self.contacts[:100]
        if self.gt is not None:
            r["final_gt"] = [round(v, 3) for v in self.gt[1:]]
            r["landing_err_m"] = round(math.hypot(self.gt[1] - W.PAD[0], self.gt[2] - W.PAD[1]), 3)
        ground = self.trace[0][4] if self.trace else 0.0
        near = [-v for _, z, v in self.land_trace if z - ground < 0.10]
        r["touchdown_mps"] = round(max(near), 3) if near else None
        r["touchdown_samples"] = len(near)
        r["land_trace"] = self.land_trace                  # (t, gt z, gt vz) while returning / landing: the profile
        states = []
        for row in self.trace:
            if not states or states[-1][1] != row[1]:
                states.append((row[0], row[1]))
        r["states"] = states
        r["px4_vs_gt_max_m"] = round(max((math.dist(row[2:5], row[5:8]) for row in self.trace), default=0.0), 3)
        r["trace"] = self.trace
        with open(self.out, "w") as fh:
            json.dump(r, fh, indent=1)
        self.get_logger().info("RESULT " + json.dumps({k: r.get(k) for k in (
            "why", "result", "search", "target", "stream_guard", "node_stream", "sim_s", "wall_s", "rtf", "map_coverage", "floor_seen_frac", "landing_err_m",
            "touchdown_mps", "never", "safety_stop", "min_wall_clearance_m", "min_wall_gap_by_kind", "px4_vs_gt_max_m", "rooms",
            "contact_msgs_total")}))


def _colour(v):
    """Scenario colour parameter -> colour or None (any colour / large object): an empty ROS parameter value cannot
    be passed on the command line (S5c d4: rcl refused '-p ask_color:='), so null is passed as 'none'."""
    return None if v in ("", "none", "None", None) else v


def main():
    rclpy.init()
    n = MissionNode()
    try:
        while rclpy.ok() and not n.done:
            rclpy.spin_once(n, timeout_sec=0.05)
    finally:
        if not n.done:
            n.finish("interrupted")
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
