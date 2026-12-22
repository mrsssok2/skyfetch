"""Offboard flight sequencer (ROS-free core of the uav_flight node). Talks to PX4 through a Px4-like interface:
offboard_control_mode / trajectory_setpoint / vehicle_command in, odometry / status / battery_pct out (px4_mock.Px4Mock
in mocks; a uXRCE-DDS adapter in ROS). All frame conversion goes through frames.py. Every carrot passes the safety filter.
"""
from __future__ import annotations

import math

from skyfetch_core import frames
from skyfetch_core.px4_mock import CMD_ARM_DISARM, CMD_DO_SET_MODE, CMD_NAV_LAND, NAV_AUTO_LAND, NAV_OFFBOARD
from skyfetch_core.safety import CLAMP, REJECT, SafetyFilter, UavState


class Flight:
    def __init__(self, px4, safety: SafetyFilter, cfg: dict, overrides: dict | None = None):
        from skyfetch_core.flags import flag
        self.px4, self.safety = px4, safety
        u = cfg["uav"]
        # flag yaw_rate_cap (INC-2026-12-21-11): commanded heading ramped at <= yaw_rate_max_dps
        self.yaw_rate = math.radians(u["yaw_rate_max_dps"]) if flag("yaw_rate_cap", overrides) else None
        # flag keepout_exact_check (INC-2026-12-22-02): carrots + their segments checked at 1.5 + planner margin
        self.keepout_margin = safety.planner_margin if flag("keepout_exact_check", overrides) else 0.0
        self._yaw_sent, self._t_sent = None, None
        self.cruise = u["cruise_speed_mps"]
        self.tol = u["arrive_tol_m"]
        self.warmup = u["offboard_warmup_setpoints"]
        self.align_max_s = u.get("door_align_max_s", 5.0)
        self._align_t0 = None
        self.vup, self.vdn = safety.vup, safety.vdn
        self.mode = "idle"
        self.streaming = True            # False = our node stopped sending (offboard_stream_stop injection)
        st = self.state()
        self.carrot = [st.x, st.y, st.z]
        self.yaw = self.heading_enu()
        self.path: list = []
        self.path_z = st.z
        self.vel_cmd = (0.0, 0.0, 0.0)
        self.sent = 0
        self.events: list[tuple] = []    # (t, kind, rule) safety-relevant decisions taken here
        self.blocked = False
        self.obstacle_ok = lambda xy: True
        self.people, self.ugv = [], None
        self.retreat = False             # person safety stop in progress (INC-2026-12-22-10)
        self.gate = None                 # door gate (door_scan.DoorGate) for "approach" / "realign" waypoints
        self.door_failed = None          # {"centre", "normal", "why"}: a door could not be aligned; we hover
        self.door_yaw = None             # heading fixed on the door normal from the approach point to the exit

    # ---- state ----------------------------------------------------------------------------------------------
    def state(self) -> UavState:
        pos, vel, _ = self.px4.odometry()
        x, y, z = frames.ned_to_enu(pos)
        vx, vy, vz = frames.ned_to_enu(vel)
        s = self.px4.status()
        return UavState(x, y, z, vx, vy, vz, s["armed"], s["landed"], self.px4.battery_pct)

    def heading_enu(self) -> float:
        return frames.yaw_ned_to_enu(self.px4.odometry()[2])

    def done(self) -> bool:
        if self.mode == "takeoff":
            return abs(self.state().z - self.path_z) < 0.08
        if self.mode in ("follow", "hold"):
            st = self.state()
            end = self.path[-1] if self.path else self.carrot[:2]
            return not self.path or (math.hypot(st.x - end[0], st.y - end[1]) < self.tol and abs(st.z - self.path_z) < 0.1
                                     and math.hypot(self.carrot[0] - end[0], self.carrot[1] - end[1]) < 1e-6)
        if self.mode == "landing":
            return not self.px4.status()["armed"]
        return True

    # ---- commands -------------------------------------------------------------------------------------------
    def takeoff(self, t: float, alt: float) -> None:
        st = self.state()
        self.carrot = [st.x, st.y, 0.0]
        self.path, self.path_z, self.mode, self.sent = [], alt, "arming", 0

    def follow(self, pts, z: float, yaw: float | None = None) -> None:
        """Fly the waypoints (pts[0] = here). A waypoint is (x, y) or (x, y, speed_mps, align_tol_m, tag):
        speed_mps (None = cruise) is the carrot speed on the segment that ENDS at it; align_tol_m (None = no wait):
        once the carrot is there, wait until the drone is within align_tol_m of it (at most door_align_max_s,
        then event align_timeout) before going on (doors.align_path). Waypoints tagged "approach" / "realign"
        (6th element = the door) are handed to self.gate; without a gate, an align timeout fails the door: the
        drone hovers and door_failed is set, it never crosses unaligned (user 2026-12-20)."""
        st = self.state()
        self._align_t0 = None
        self.door_failed = None
        self.door_yaw = None
        self.carrot = [st.x, st.y, self.carrot[2] if self.mode in ("follow", "hold", "takeoff", "velocity") else st.z]
        self.path, self.path_z, self.mode, self.blocked = [tuple(p) for p in pts[1:]] or [tuple(pts[0])], z, "follow", False
        self.fixed_yaw = yaw

    def hold(self) -> None:
        """Hover here. In commanded flight (takeoff / follow / hold) keep the COMMANDED altitude: done() accepts
        +-0.08 m, so freezing the measured z would settle low (INC-2026-12-18-06). Otherwise hold the measured z."""
        st = self.state()
        if st.landed:
            z = st.z
        elif self.mode in ("takeoff", "follow", "hold"):
            z = self.path_z
        else:
            z = max(st.z, 0.3)
        self.carrot, self.path, self.mode = [st.x, st.y, z], [], "hold"
        self.path_z = z
        self.door_yaw = None

    def set_yaw(self, yaw: float) -> None:
        self.fixed_yaw = yaw
        self.yaw = yaw

    def velocity(self, v) -> None:
        st = self.state()
        self.carrot = [st.x, st.y, st.z]
        self.vel_cmd, self.mode, self.path = tuple(v), "velocity", []

    def land(self, t: float) -> str:
        """PX4 land mode at the current xy (motors stop only after PX4 detects the landing)."""
        self.mode = "landing"
        return self.px4.vehicle_command(t, CMD_NAV_LAND)

    def resume_offboard(self, t: float, z_min: float = 0.3) -> str:
        """Stop a PX4 landing and hover (used when a person comes under a descending drone)."""
        st = self.state()
        self.carrot = [st.x, st.y, max(st.z, z_min)]
        self.path, self.path_z, self.mode = [], self.carrot[2], "hold"
        self._send(t)
        return self.px4.vehicle_command(t, CMD_DO_SET_MODE, 1, 6)

    # ---- tick -----------------------------------------------------------------------------------------------
    def _send(self, t: float) -> None:
        if not self.streaming:
            return
        self.px4.offboard_control_mode(t)
        if self.mode == "landing":
            # PX4 AUTO_LAND owns trajectory_setpoint: ours (hover, vz NaN) on the same uORB topic made the land
            # detector drop in_descend and it never detected the landing (INC-2026-12-20-09). Heartbeat only.
            return
        self.px4.trajectory_setpoint(t, position=frames.enu_to_ned(tuple(self.carrot)),
                                     heading=frames.yaw_enu_to_ned(self._ramped_yaw(t)))
        self.sent += 1

    def _ramped_yaw(self, t: float) -> float:
        """The heading to send: self.yaw, or (flag yaw_rate_cap) a step towards it of at most yaw_rate * dt."""
        if self.yaw_rate is None:
            return self.yaw
        if self._yaw_sent is None:
            self._yaw_sent, self._t_sent = self.heading_enu(), t
        dt = max(0.0, t - self._t_sent) if self._t_sent is not None else 0.0
        d = frames.wrap(self.yaw - self._yaw_sent)
        lim = self.yaw_rate * dt
        self._yaw_sent = frames.wrap(self._yaw_sent + max(-lim, min(lim, d)))
        self._t_sent = t
        return self._yaw_sent

    def _try_carrot(self, t: float, new, st: UavState) -> bool:
        if self.retreat:                 # person safety stop: the drone is inside the band; never TOWARDS anyone
            d = self.safety.filter_setpoint(st, new, (), self.ugv, margin=self.keepout_margin)
            if d.action != REJECT and any(math.hypot(d.setpoint[0] - p[0], d.setpoint[1] - p[1]) <
                                          math.hypot(st.x - p[0], st.y - p[1]) - 0.02 for p in self.people):
                self.events.append((t, "carrot_reject", "people"))
                self.blocked = True
                return False
        else:
            d = self.safety.filter_setpoint(st, new, self.people, self.ugv, margin=self.keepout_margin)
        if d.action == REJECT:
            self.events.append((t, "carrot_reject", d.rule))
            self.blocked = True
            return False
        if not self.obstacle_ok(d.setpoint[:2]):
            self.events.append((t, "clamp", "obstacle"))
            self.blocked = True
            return False
        if d.action == CLAMP:
            self.events.append((t, "clamp", d.rule))
            if d.setpoint == tuple(self.carrot):
                self.blocked = True
                return False
        self.carrot = list(d.setpoint)
        return True

    def _aligned(self, t: float, tgt, st: UavState):
        """True = within the waypoint's align tolerance (or none), False = still waiting, None = timed out."""
        tol = tgt[3] if len(tgt) > 3 else None
        if not tol:
            return True
        if self._align_t0 is None:
            self._align_t0 = t
        if math.hypot(st.x - tgt[0], st.y - tgt[1]) <= tol:
            self._align_t0 = None
            return True
        if t - self._align_t0 >= self.align_max_s:
            self.events.append((t, "align_timeout", f"{math.hypot(st.x - tgt[0], st.y - tgt[1]):.3f}"))
            self._align_t0 = None
            return None
        return False

    def _fail_door(self, t: float, tgt, why: str) -> None:
        door = tgt[5] if len(tgt) > 5 else {"centre": tuple(tgt[:2]), "normal": None}
        self.door_failed = {"centre": tuple(door["centre"]), "normal": door.get("normal"), "why": why}
        self.events.append((t, "door_failed", why))
        self.hold()

    def in_door_crossing(self) -> bool:
        """True from the moment the drone is at a door's approach point (gate measuring / realigning) until it has
        reached the door's exit point: a crossing must never be interrupted by a hold (room-C dev prep, 2026-12-21:
        a target confirmed mid-door held the drone in the doorway, where no path leads out)."""
        if self.gate is not None and self.gate.active:
            return True
        tag = self.path[0][4] if self.path and len(self.path[0]) > 4 else None
        return tag in ("realign", "door", "exit")

    def _door_step(self, t: float, tgt, st: UavState) -> None:
        door = tgt[5] if len(tgt) > 5 else None
        if door is not None and door.get("normal") is not None:
            # turn to the door normal HERE, before measuring; no yaw change from here to the exit (INC-11)
            self.door_yaw = math.atan2(door["normal"][1], door["normal"][0])
        if self.gate is None:
            ok = self._aligned(t, tgt, st)
            if ok:
                self.path.pop(0)
            elif ok is None:
                self._fail_door(t, tgt, "align timeout (no gate)")
            return
        act, val = self.gate.at(t, st, self.path, self.heading_enu())
        if act == "go":
            self.path.pop(0)
        elif act == "replace":
            self.path = list(val) + self.path[3:]
        elif act == "fail":
            self._fail_door(t, tgt, val)

    def tick(self, t: float, dt: float) -> None:
        st = self.state()
        if self.mode == "arming":
            self._send(t)
            if self.sent >= self.warmup:
                if self.px4.status()["nav_state"] != NAV_OFFBOARD:
                    self.px4.vehicle_command(t, CMD_DO_SET_MODE, 1, 6)
                elif not self.px4.status()["armed"]:
                    self.px4.vehicle_command(t, CMD_ARM_DISARM, 1)
                else:
                    self.mode = "takeoff"
            return
        if self.mode == "takeoff":
            self.carrot[2] = min(self.path_z, self.carrot[2] + self.vup * dt)
        elif self.mode == "follow" and self.path:
            tgt = self.path[0]
            dx, dy = tgt[0] - self.carrot[0], tgt[1] - self.carrot[1]
            d = math.hypot(dx, dy)
            step = (tgt[2] if len(tgt) > 2 and tgt[2] else self.cruise) * dt
            lag = math.hypot(st.x - self.carrot[0], st.y - self.carrot[1])
            if lag > 0.6:
                step = 0.0                                   # wait for the drone to catch up with the carrot
            dz = self.path_z - self.carrot[2]
            nz = self.carrot[2] + max(-self.vdn * dt, min(self.vup * dt, dz))
            if d <= step:
                new = (tgt[0], tgt[1], nz)
                if self._try_carrot(t, new, st) and len(self.path) > 1:
                    if len(tgt) > 4 and tgt[4] in ("approach", "realign"):
                        self._door_step(t, tgt, st)
                    elif self._aligned(t, tgt, st):
                        if len(tgt) > 4 and tgt[4] == "exit":
                            self.door_yaw = None
                        self.path.pop(0)
            else:
                new = (self.carrot[0] + dx / d * step, self.carrot[1] + dy / d * step, nz)
                self._try_carrot(t, new, st)
            if self.door_yaw is not None:
                self.yaw = self.door_yaw
            elif d > 0.05 and getattr(self, "fixed_yaw", None) is None:
                self.yaw = math.atan2(dy, dx)
            elif getattr(self, "fixed_yaw", None) is not None:
                self.yaw = self.fixed_yaw
        elif self.mode == "velocity":
            v = self.vel_cmd
            new = (self.carrot[0] + v[0] * dt, self.carrot[1] + v[1] * dt, self.carrot[2] + v[2] * dt)
            if math.hypot(st.x - self.carrot[0], st.y - self.carrot[1]) < 0.4:
                self._try_carrot(t, new, st)
        elif self.mode == "hold":
            if getattr(self, "fixed_yaw", None) is not None:
                self.yaw = self.fixed_yaw
        if self.mode != "idle":
            self._send(t)

    def heading_error(self) -> float:
        return abs(frames.wrap(self.yaw - self.heading_enu()))

    def in_px4_land(self) -> bool:
        return self.px4.status()["nav_state"] == NAV_AUTO_LAND
