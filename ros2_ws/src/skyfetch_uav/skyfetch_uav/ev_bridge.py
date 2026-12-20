"""External vision for PX4 from Gazebo ground truth (design.md §2: indoors, no GPS).

/uav/gt_odom (nav_msgs/Odometry: world = map frame, ENU, FLU body; from the model's gz OdometryPublisher)
  -> /uav/fmu/in/vehicle_visual_odometry (px4_msgs/VehicleOdometry: NED position, NED<-FRD attitude).
Position + attitude only (EKF2_EV_CTRL = 11: hpos + vpos + yaw); velocity is NaN. Timestamps 0 = PX4 stamps on arrival
(see Px4Ros._stamp). Frame conversions only through skyfetch_core.frames.
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from skyfetch_core import frames

NAN = float("nan")
POS_VAR, ATT_VAR = 1e-4, 1e-4          # GT: small but not zero (EKF2 clamps with EKF2_EVP_NOISE / EKF2_EVA_NOISE)


def to_vehicle_odometry(p_enu, q_enu_flu) -> VehicleOdometry:
    m = VehicleOdometry()
    m.timestamp = 0
    m.timestamp_sample = 0
    m.pose_frame = VehicleOdometry.POSE_FRAME_NED
    m.position = [float(v) for v in frames.enu_to_ned(p_enu)]
    m.q = [float(v) for v in frames.quat_enu_flu_to_ned_frd(q_enu_flu)]
    m.velocity_frame = VehicleOdometry.VELOCITY_FRAME_NED
    m.velocity = [NAN] * 3
    m.angular_velocity = [NAN] * 3
    m.position_variance = [POS_VAR] * 3
    m.orientation_variance = [ATT_VAR] * 3
    m.velocity_variance = [NAN] * 3
    m.reset_counter = 0
    m.quality = 100
    return m


class EvBridge(Node):
    def __init__(self):
        super().__init__("ev_bridge")
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub = self.create_publisher(VehicleOdometry, "/uav/fmu/in/vehicle_visual_odometry", qos)
        self.create_subscription(Odometry, "/uav/gt_odom", self.on_odom, 10)
        self.n = 0

    def on_odom(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.w, q.x, q.y, q.z)):
            return
        self.pub.publish(to_vehicle_odometry((p.x, p.y, p.z), (q.w, q.x, q.y, q.z)))
        self.n += 1
        if self.n == 1:
            self.get_logger().info(f"first EV sample: enu=({p.x:.3f}, {p.y:.3f}, {p.z:.3f})")


def main():
    rclpy.init()
    n = EvBridge()
    try:
        rclpy.spin(n)
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
