"""PX4 over uXRCE-DDS with the SAME interface as skyfetch_core.px4_mock.Px4Mock, so skyfetch_core.flight.Flight runs
unchanged on the mock and on PX4 SITL. Values stay in PX4 units/frames (NED); Flight converts through frames.py.

Topic names: /<ns>/fmu/in/<name> and /<ns>/fmu/out/<name>[_vN] (v1.16+ may suffix a message version; the suffix is
discovered at runtime). Subscriptions use best-effort QoS (PX4 publishes best-effort; default QoS would not connect).
"""
from __future__ import annotations

import math
import re

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import (BatteryStatus, OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleCommandAck, VehicleLandDetected, VehicleOdometry, VehicleStatus)

NAN = float("nan")
QOS_SUB = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
QOS_PUB = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
OUT = {"vehicle_odometry": VehicleOdometry, "vehicle_status": VehicleStatus,
       "vehicle_land_detected": VehicleLandDetected, "battery_status": BatteryStatus,
       "vehicle_command_ack": VehicleCommandAck}


def quat_to_heading(q) -> float:
    """PX4 q = (w, x, y, z), FRD body in NED -> heading (rad, 0 = North, clockwise)."""
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class Px4Ros:
    def __init__(self, node: Node, ns: str = "uav"):
        self.node, self.ns = node, ns.strip("/")
        p = f"/{self.ns}/fmu/in/" if self.ns else "/fmu/in/"
        self.pub_ocm = node.create_publisher(OffboardControlMode, p + "offboard_control_mode", QOS_PUB)
        self.pub_sp = node.create_publisher(TrajectorySetpoint, p + "trajectory_setpoint", QOS_PUB)
        self.pub_cmd = node.create_publisher(VehicleCommand, p + "vehicle_command", QOS_PUB)
        self.odom = self.vstatus = self.land = self.battery = None
        self.acks: list = []
        self.subscribed: dict[str, str] = {}
        self.last_cmd: dict[tuple, float] = {}
        self.battery_pct = 100.0
        self.touchdown_speeds: list[float] = []
        self._was_landed = None
        from skyfetch_core.stream_log import StreamLog
        self.stream = StreamLog()          # every publish at full rate, node sim time (user 2026-12-21, decision 3)
        self.connect()

    def _now(self) -> float:
        return self.node.get_clock().now().nanoseconds * 1e-9

    # ---- discovery --------------------------------------------------------------------------------------------
    def connect(self) -> bool:
        """Subscribe to every /ns/fmu/out/<name>[_vN] topic that exists now; returns True when all are subscribed."""
        names = [n for n, _ in self.node.get_topic_names_and_types()]
        base = f"/{self.ns}/fmu/out/" if self.ns else "/fmu/out/"
        for key, typ in OUT.items():
            if key in self.subscribed:
                continue
            pat = re.compile(re.escape(base + key) + r"(_v\d+)?$")
            found = sorted(n for n in names if pat.match(n))
            if found:
                topic = found[-1]
                self.node.create_subscription(typ, topic, lambda m, k=key: self._on(k, m), QOS_SUB)
                self.subscribed[key] = topic
        return all(k in self.subscribed for k in ("vehicle_odometry", "vehicle_status", "vehicle_land_detected"))

    def _on(self, key: str, m) -> None:
        if key == "vehicle_odometry":
            self.odom = m
        elif key == "vehicle_status":
            self.vstatus = m
            self.stream.nav(self._now(), m.nav_state)
        elif key == "vehicle_land_detected":
            if self._was_landed is False and m.landed and self.odom is not None:
                self.touchdown_speeds.append(float(self.odom.velocity[2]))
            self._was_landed = bool(m.landed)
            self.land = m
        elif key == "battery_status":
            self.battery = m
            if not math.isnan(m.remaining) and m.remaining >= 0:
                self.battery_pct = 100.0 * m.remaining
        elif key == "vehicle_command_ack":
            self.acks.append((m.command, m.result))

    def ready(self) -> bool:
        return self.odom is not None and self.vstatus is not None and self.land is not None

    # ---- Px4Mock-compatible inputs ------------------------------------------------------------------------------
    @staticmethod
    def _stamp() -> int:
        """0 = PX4 stamps the message on arrival with its own clock (ucdr deserializer: `if (timestamp == 0) timestamp =
        hrt_absolute_time()`). Any other value is treated as AGENT wall-clock time and shifted by the timesync offset,
        so a ROS sim-time stamp would be meaningless there (S3 finding; in S2 PX4 happened to clamp it to 'now')."""
        return 0

    def offboard_control_mode(self, t: float) -> None:
        m = OffboardControlMode()
        m.timestamp = self._stamp()
        m.position, m.velocity, m.acceleration, m.attitude, m.body_rate = True, False, False, False, False
        self.pub_ocm.publish(m)
        self.stream.record("offboard_control_mode", self._now())

    def trajectory_setpoint(self, t: float, position=None, velocity=None, heading=None) -> None:
        m = TrajectorySetpoint()
        m.timestamp = self._stamp()
        m.position = [float(v) for v in position] if position is not None else [NAN] * 3
        m.velocity = [float(v) for v in velocity] if velocity is not None else [NAN] * 3
        m.acceleration = [NAN] * 3
        m.jerk = [NAN] * 3
        m.yaw = float(heading) if heading is not None else NAN
        m.yawspeed = NAN
        self.pub_sp.publish(m)
        self.stream.record("trajectory_setpoint", self._now())

    def vehicle_command(self, t: float, cmd: int, p1: float = 0.0, p2: float = 0.0) -> str:
        """Send a command (asynchronous: the ack arrives on vehicle_command_ack). Repeats limited to 2 Hz."""
        key = (cmd, p1, p2)
        if t - self.last_cmd.get(key, -1e9) < 0.5:
            return "THROTTLED"
        self.last_cmd[key] = t
        m = VehicleCommand()
        m.timestamp = self._stamp()
        m.command, m.param1, m.param2 = int(cmd), float(p1), float(p2)
        m.target_system, m.target_component, m.source_system, m.source_component = 1, 1, 1, 1
        m.from_external = True
        self.pub_cmd.publish(m)
        return "SENT"

    # ---- Px4Mock-compatible outputs -----------------------------------------------------------------------------
    def odometry(self):
        o = self.odom
        if o is None:
            return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0
        return tuple(float(v) for v in o.position), tuple(float(v) for v in o.velocity), quat_to_heading(o.q)

    def status(self) -> dict:
        s, ld = self.vstatus, self.land
        if s is None:
            return {"armed": False, "nav_state": "UNKNOWN", "failsafe": False, "landed": True}
        nav = {VehicleStatus.NAVIGATION_STATE_OFFBOARD: "OFFBOARD", VehicleStatus.NAVIGATION_STATE_AUTO_LAND: "AUTO_LAND",
               VehicleStatus.NAVIGATION_STATE_POSCTL: "POSCTL"}.get(s.nav_state, f"NAV_{s.nav_state}")
        return {"armed": s.arming_state == VehicleStatus.ARMING_STATE_ARMED, "nav_state": nav,
                "failsafe": bool(s.failsafe), "landed": bool(ld.landed) if ld is not None else True}
