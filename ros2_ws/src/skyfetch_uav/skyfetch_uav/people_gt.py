"""People input from the simulator (design.md §4: /skyfetch/people = ground truth in sim; flag people_input).
Sources, both ground truth:
  * a 2 Hz poll of `gz model -m <name> -p` for every model whose name starts with "mannequin" (works for STATIC models;
    the first Gazebo try, run p1 060815, got nothing from the pose/info stream with a static mannequin);
  * the world's pose list (ros_gz_bridge /world/<w>/pose/info -> tf2_msgs/TFMessage), if it carries them.
Publishes the latest xy of every person as a geometry_msgs/PoseArray on /skyfetch/people at 10 Hz.
The detector may only ADD caution (user 2026-12-21); it never removes a person from this list."""
import re
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

POSE_RE = re.compile(r"\[\s*([-\d.e]+)\s+([-\d.e]+)\s+([-\d.e]+)\s*\]")


def gz_people(world: str) -> dict:
    """{name: (x, y)} of every model named mannequin* (gz CLI, ground truth)."""
    out = {}
    try:
        names = subprocess.run(["gz", "model", "--list"], capture_output=True, text=True, timeout=5).stdout
        for n in re.findall(r"-\s*(mannequin\S*)", names):
            txt = subprocess.run(["gz", "model", "-m", n, "-p"], capture_output=True, text=True, timeout=5).stdout
            m = POSE_RE.search(txt)
            if m:
                out[n] = (float(m.group(1)), float(m.group(2)))
    except (subprocess.SubprocessError, OSError):
        pass
    return out


class PeopleGt(Node):
    def __init__(self):
        super().__init__("people_gt")
        self.declare_parameter("world", "skyfetch_lab")
        self.world = self.get_parameter("world").value
        self.pub = self.create_publisher(PoseArray, "/skyfetch/people", 5)
        self.create_subscription(TFMessage, f"/world/{self.world}/pose/info", self.on_poses, 5)
        self.people: dict = {}
        self.lock = threading.Lock()
        self.polls = 0
        threading.Thread(target=self._poll, daemon=True).start()
        self.create_timer(0.1, self.publish)

    def _poll(self):
        while rclpy.ok():
            p = gz_people(self.world)
            with self.lock:
                self.people.update(p)
                self.polls += 1
            time.sleep(0.5)

    def on_poses(self, m: TFMessage):
        with self.lock:
            for tf in m.transforms:
                n = tf.child_frame_id.split("::")[0]
                if n.startswith("mannequin"):
                    self.people[n] = (tf.transform.translation.x, tf.transform.translation.y)

    def publish(self):
        out = PoseArray()
        out.header.frame_id = "map"
        out.header.stamp = self.get_clock().now().to_msg()
        with self.lock:
            for x, y in self.people.values():
                p = Pose()
                p.position.x, p.position.y = x, y
                out.poses.append(p)
        self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(PeopleGt())


if __name__ == "__main__":
    main()
