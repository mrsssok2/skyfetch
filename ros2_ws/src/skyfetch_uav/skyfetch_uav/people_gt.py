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


def gz_names():
    """mannequin* model names, or None if gz did not answer (then NO fresh 'nobody' sample is published)."""
    try:
        r = subprocess.run(["gz", "model", "--list"], capture_output=True, text=True, timeout=5)
    except (subprocess.SubprocessError, OSError):
        return None
    if r.returncode != 0 or "Available models" not in r.stdout:
        return None
    return re.findall(r"-\s*(mannequin\S*)", r.stdout)


def gz_pose(name: str):
    try:
        txt = subprocess.run(["gz", "model", "-m", name, "-p"], capture_output=True, text=True, timeout=5).stdout
    except (subprocess.SubprocessError, OSError):
        return None
    m = POSE_RE.search(txt)
    return None if m is None else (float(m.group(1)), float(m.group(2)))


class PeopleGt(Node):
    def __init__(self):
        super().__init__("people_gt")
        self.declare_parameter("world", "skyfetch_lab")
        self.world = self.get_parameter("world").value
        self.pub = self.create_publisher(PoseArray, "/skyfetch/people", 5)
        self.create_subscription(TFMessage, f"/world/{self.world}/pose/info", self.on_poses, 5)
        self.people: dict = {}
        self.sample_t = None              # sim time the latest complete sample was TAKEN (the message stamp)
        self.lock = threading.Lock()
        self.polls = 0
        threading.Thread(target=self._poll, daemon=True).start()
        self.create_timer(0.1, self.publish)

    def _poll(self):
        """INC-2026-12-22-07 (a): poll as fast as gz answers (names re-listed every 2 s); each sample stamped with the
        sim time at its start, published at once; a stalled gz makes the age grow (the mission then waits / refuses)."""
        names, t_list, listed = [], -1e9, False
        while rclpy.ok():
            if time.monotonic() - t_list > 2.0:
                got_names, t_list = gz_names(), time.monotonic()
                if got_names is not None:
                    names, listed = got_names, True
            if not listed:                # never listed successfully: no sample at all
                time.sleep(0.2)
                continue
            t0 = self.get_clock().now()
            got = {n: gz_pose(n) for n in names}
            with self.lock:
                self.people.update({n: p for n, p in got.items() if p is not None})
                if all(p is not None for p in got.values()):
                    self.sample_t = t0
                self.polls += 1
            self.publish()
            if not names:
                time.sleep(0.2)

    def on_poses(self, m: TFMessage):
        with self.lock:
            for tf in m.transforms:
                n = tf.child_frame_id.split("::")[0]
                if n.startswith("mannequin"):
                    self.people[n] = (tf.transform.translation.x, tf.transform.translation.y)

    def publish(self):
        out = PoseArray()
        out.header.frame_id = "map"
        with self.lock:
            if self.sample_t is None:
                return                    # nothing sampled yet: no message (the node waits for expected people)
            out.header.stamp = self.sample_t.to_msg()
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
