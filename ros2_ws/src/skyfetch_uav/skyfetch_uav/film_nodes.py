"""DEMO ONLY (flag demo_film, README film). Two small nodes, started by the run scripts only with DEMO_FILM=true:
  film_cameraman: follows a robot's ground-truth odometry (param odom_topic) with the render-only camera model
                  `film_camera` via /world/<w>/set_pose (bridged ros_gz_interfaces/SetEntityPose), 10 Hz sim time.
  film_recorder:  saves /film/image frames as <out>/<sim seconds>.jpg (the header stamp = sim time).
Neither publishes anything the mission or the hexapod program reads."""
import math
import os

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image

from skyfetch_core.film import Follow


class Cameraman(Node):
    def __init__(self):
        super().__init__("film_cameraman", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.declare_parameter("odom_topic", "/uav/gt_odom")
        self.declare_parameter("world", "skyfetch_lab")
        self.declare_parameter("start_x", 1.0)
        self.declare_parameter("start_y", 1.0)
        from ros_gz_interfaces.srv import SetEntityPose
        self.Srv = SetEntityPose
        w = self.get_parameter("world").value
        self.cli = self.create_client(SetEntityPose, f"/world/{w}/set_pose")
        self.f = Follow()
        self.target = (float(self.get_parameter("start_x").value), float(self.get_parameter("start_y").value))
        self.last_t = None
        self.busy = False
        self.sent = 0
        self.create_subscription(Odometry, self.get_parameter("odom_topic").value, self.on_odom, 10)
        self.create_timer(0.1, self.tick)

    def on_odom(self, m):
        self.target = (m.pose.pose.position.x, m.pose.pose.position.y)

    def tick(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.0 if self.last_t is None else t - self.last_t
        self.last_t = t
        self.f.update(*self.target, dt)
        if self.busy or not self.cli.service_is_ready():
            return
        (x, y, z), (qx, qy, qz, qw) = self.f.pose()
        r = self.Srv.Request()
        r.entity.name = "film_camera"
        r.entity.type = 2                       # MODEL
        r.pose.position.x, r.pose.position.y, r.pose.position.z = x, y, z
        r.pose.orientation.x, r.pose.orientation.y, r.pose.orientation.z, r.pose.orientation.w = qx, qy, qz, qw
        self.busy = True
        fut = self.cli.call_async(r)
        fut.add_done_callback(self._done)

    def _done(self, fut):
        self.busy = False
        self.sent += 1
        if self.sent in (1, 100) or self.sent % 1000 == 0:
            ok = getattr(fut.result(), "success", None)
            self.get_logger().info(f"set_pose #{self.sent} success={ok}")


class Recorder(Node):
    def __init__(self):
        super().__init__("film_recorder", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.declare_parameter("out", "")
        self.out = self.get_parameter("out").value
        os.makedirs(self.out, exist_ok=True)
        self.n = 0
        self.create_subscription(Image, "/film/image", self.on_image, 30)

    def on_image(self, m):
        from PIL import Image as PImage
        from skyfetch_core.perception import image_rgb
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        rgb = image_rgb(m.height, m.width, m.step, m.encoding, m.data)
        PImage.fromarray(rgb).save(os.path.join(self.out, f"{t:010.3f}.jpg"), quality=88)
        self.n += 1
        if self.n in (1, 100) or self.n % 1000 == 0:
            self.get_logger().info(f"film frame #{self.n} at sim {t:.2f}")


def _spin(cls):
    rclpy.init()
    n = cls()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


def cameraman():
    _spin(Cameraman)


def recorder():
    _spin(Recorder)
