"""People input from the simulator (design.md §4: /skyfetch/people = ground truth in sim; flag people_input).
Subscribes the world's pose list (ros_gz_bridge /world/<w>/pose/info -> tf2_msgs/TFMessage) and publishes the
xy of every model whose name starts with "mannequin" as a geometry_msgs/PoseArray on /skyfetch/people at <= 10 Hz.
The detector may only ADD caution (user 2026-12-21); it never removes a person from this list."""
import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node
from tf2_msgs.msg import TFMessage


class PeopleGt(Node):
    def __init__(self):
        super().__init__("people_gt")
        self.declare_parameter("world", "skyfetch_lab")
        w = self.get_parameter("world").value
        self.pub = self.create_publisher(PoseArray, "/skyfetch/people", 5)
        self.create_subscription(TFMessage, f"/world/{w}/pose/info", self.on_poses, 5)
        self.last = None

    def on_poses(self, m: TFMessage):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.last is not None and now - self.last < 0.1:
            return
        self.last = now
        out = PoseArray()
        out.header.frame_id = "map"
        out.header.stamp = self.get_clock().now().to_msg()
        for tf in m.transforms:
            if tf.child_frame_id.split("::")[0].startswith("mannequin"):
                p = Pose()
                p.position.x, p.position.y = tf.transform.translation.x, tf.transform.translation.y
                out.poses.append(p)
        self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(PeopleGt())


if __name__ == "__main__":
    main()
