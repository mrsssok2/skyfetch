"""A fake PX4 (SITL-like) for mocks: the parts of PX4 behaviour our offboard code depends on. NOT physics.

Interface mirrors the uXRCE-DDS topics (NED, PX4 units):
  in : offboard_control_mode(t), trajectory_setpoint(t, position_ned | None, velocity_ned | None, heading),
       vehicle_command(t, cmd, p1, p2) -> ACCEPTED / DENIED
  out: odometry() (NED pos / vel / heading), status() (arming, nav_state, failsafe), land_detected(), battery_pct
Behaviour modelled (config/px4_params.yaml names):
  - switching to offboard is DENIED unless OffboardControlMode arrived in the last 0.5 s
  - arming is DENIED unless landed and in offboard (or position) mode; disarm in the air is DENIED (no force flag)
  - offboard stream lost for COM_OF_LOSS_T -> failsafe AUTO_LAND (COM_OBL_RC_ACT=4)
  - NAV_LAND: descend at MPC_LAND_SPEED holding xy; landed -> auto-disarm after COM_DISARM_LAND
  - in AUTO_LAND an external trajectory_setpoint without a descent velocity restarts the land detection (PX4 v1.17:
    it shares uORB trajectory_setpoint with the land task, the land detector's in_descend drops and ground contact
    never holds; INC-2026-12-20-09)
  - velocity limits MPC_XY_VEL_MAX / MPC_Z_VEL_MAX_UP / _DN; first-order velocity response; battery drain when armed
"""
from __future__ import annotations

import math

from skyfetch_core.config import load_yaml

ACCEPTED, DENIED = "ACCEPTED", "DENIED"
CMD_DO_SET_MODE, CMD_ARM_DISARM, CMD_NAV_LAND = 176, 400, 21
NAV_POSCTL, NAV_OFFBOARD, NAV_AUTO_LAND = "POSCTL", "OFFBOARD", "AUTO_LAND"


class Px4Mock:
    def __init__(self, pos_ned=(0.0, 0.0, 0.0), heading=0.0, params: dict | None = None,
                 battery_pct: float = 100.0, drain_pct_per_s: float = 0.02, tau_s: float = 0.4, kp: float = 1.2):
        p = params or load_yaml("px4_params.yaml")["params"]
        self.of_loss_t = p["COM_OF_LOSS_T"]
        self.vxy, self.vup, self.vdn = p["MPC_XY_VEL_MAX"], p["MPC_Z_VEL_MAX_UP"], p["MPC_Z_VEL_MAX_DN"]
        self.land_speed, self.disarm_land_s = p["MPC_LAND_SPEED"], p["COM_DISARM_LAND"]
        self.pos = list(pos_ned)
        self.vel = [0.0, 0.0, 0.0]
        self.heading = heading
        self.armed = False
        self.nav_state = NAV_POSCTL
        self.failsafe = False
        self.landed = pos_ned[2] >= -0.02
        self.battery_pct = battery_pct
        self.drain = drain_pct_per_s
        self.tau, self.kp = tau_s, kp
        self.last_ocm_t = -math.inf
        self.sp_pos = None
        self.sp_vel = None
        self.sp_heading = heading
        self.landed_since = 0.0 if self.landed else None
        self.t = 0.0
        self.log: list[tuple] = []                  # (t, event, detail) for scoring / debugging
        self.touchdown_speeds: list[float] = []

    # ---- inputs ---------------------------------------------------------------------------------------------
    def offboard_control_mode(self, t: float) -> None:
        self.last_ocm_t = t

    def trajectory_setpoint(self, t: float, position=None, velocity=None, heading=None) -> None:
        if self.nav_state == NAV_AUTO_LAND and (velocity is None or not velocity[2] > 0.23):
            self.ext_sp_in_land_t = t
        self.sp_pos = list(position) if position is not None else None
        self.sp_vel = list(velocity) if velocity is not None else None
        if heading is not None and not math.isnan(heading):
            self.sp_heading = heading

    def vehicle_command(self, t: float, cmd: int, p1: float = 0.0, p2: float = 0.0) -> str:
        res = DENIED
        if cmd == CMD_DO_SET_MODE and p1 == 1 and p2 == 6:
            if t - self.last_ocm_t <= 0.5 and (self.sp_pos is not None or self.sp_vel is not None):
                self.nav_state, self.failsafe, res = NAV_OFFBOARD, False, ACCEPTED
        elif cmd == CMD_ARM_DISARM:
            if p1 == 1 and self.landed and self.nav_state in (NAV_OFFBOARD, NAV_POSCTL) and not self.armed:
                self.armed, res = True, ACCEPTED
            elif p1 == 0 and self.landed:
                self.armed, res = False, ACCEPTED
            elif p1 == 0:
                self.log.append((t, "disarm_denied_in_air", ""))
        elif cmd == CMD_NAV_LAND:
            if self.armed:
                self.nav_state, res = NAV_AUTO_LAND, ACCEPTED
        self.log.append((t, "cmd", (cmd, p1, p2, res)))
        return res

    # ---- outputs --------------------------------------------------------------------------------------------
    def odometry(self):
        return tuple(self.pos), tuple(self.vel), self.heading

    def status(self):
        return {"armed": self.armed, "nav_state": self.nav_state, "failsafe": self.failsafe, "landed": self.landed}

    # ---- simulation step ------------------------------------------------------------------------------------
    def step(self, t: float, dt: float) -> None:
        self.t = t
        if self.nav_state == NAV_OFFBOARD and t - self.last_ocm_t > self.of_loss_t:
            self.nav_state, self.failsafe = NAV_AUTO_LAND, True
            self.log.append((t, "failsafe", "offboard_loss -> AUTO_LAND"))
        want = [0.0, 0.0, 0.0]
        if self.armed:
            if self.nav_state == NAV_OFFBOARD:
                if self.sp_pos is not None:
                    want = [self.kp * (self.sp_pos[i] - self.pos[i]) for i in range(3)]
                    if self.sp_vel is not None:
                        want = [want[i] + self.sp_vel[i] for i in range(3)]
                elif self.sp_vel is not None:
                    want = list(self.sp_vel)
            elif self.nav_state == NAV_AUTO_LAND:
                want = [0.0, 0.0, self.land_speed]
            elif self.nav_state == NAV_POSCTL:
                want = [0.0, 0.0, 0.0]
            s = math.hypot(want[0], want[1])
            if s > self.vxy:
                want[0] *= self.vxy / s
                want[1] *= self.vxy / s
            want[2] = max(-self.vup, min(self.vdn, want[2]))     # NED: negative = up
            if self.landed and want[2] > 0:
                want = [0.0, 0.0, 0.0]                           # cannot push into the floor
        a = min(1.0, dt / self.tau)
        self.vel = [self.vel[i] + a * (want[i] - self.vel[i]) for i in range(3)]
        if self.landed and not (self.armed and want[2] < -0.01):    # on the floor unless commanded up
            self.vel = [0.0, 0.0, 0.0]
        self.pos = [self.pos[i] + self.vel[i] * dt for i in range(3)]
        if self.pos[2] >= 0.0:                                   # floor contact
            if not self.landed:
                self.touchdown_speeds.append(self.vel[2])
                self.log.append((t, "touchdown", round(self.vel[2], 3)))
            self.pos[2], self.vel = 0.0, [0.0, 0.0, 0.0]
            if not self.landed:
                self.landed, self.landed_since = True, t
        elif self.pos[2] < -0.05:
            self.landed, self.landed_since = False, None
        since = max(self.landed_since, getattr(self, "ext_sp_in_land_t", -1e9) + 0.33) if self.landed else None
        if self.landed and self.armed and self.nav_state == NAV_AUTO_LAND and t - since >= self.disarm_land_s:
            self.armed = False
            self.nav_state = NAV_POSCTL
            self.log.append((t, "auto_disarm", "landed"))
        if self.armed:
            self.battery_pct = max(0.0, self.battery_pct - self.drain * dt)
        dh = (self.sp_heading - self.heading + math.pi) % (2 * math.pi) - math.pi
        self.heading += max(-0.8 * dt, min(0.8 * dt, dh))
