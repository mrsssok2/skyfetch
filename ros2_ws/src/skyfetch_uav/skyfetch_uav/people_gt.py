"""People input from the simulator (design.md §4: /skyfetch/people = ground truth in sim; flag people_input).

INC-2026-12-22-07: the input must be FRESH (the mission refuses a takeoff on a people input older than 0.2 s).
  * Each mannequin* model carries gz's PosePublisher (static, 20 Hz): its pose arrives on /model/<name>/pose_static
    (bridged as tf2_msgs/TFMessage) stamped with the sim time it was taken. The gz CLI is far too slow for this
    (4-16 s input age in the Gazebo dev safety suite).
  * The CLI listing (every 2 s, slow) only establishes WHICH people exist. "Nobody" is published (stamped now) only
    while the last successful listing, which found no mannequin, is <= NOBODY_VALID_S old; else nothing.
  * With people: the message stamp is the OLDEST of their latest samples; a person without a sample = no message.
Published on /skyfetch/people (geometry_msgs/PoseArray) at 20 Hz. The detector never removes a person (user 2026-12-21)."""
import re
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node
from rclpy.time import Time
from tf2_msgs.msg import TFMessage


NOBODY_VALID_S = 15.0    # a successful listing without any mannequin counts as "nobody" this long (people are spawned
                         # only at the start of a run / case in this project)


def gz_names():
    """mannequin* model names, or None if gz did not answer."""
    try:
        r = subprocess.run(["gz", "model", "--list"], capture_output=True, text=True, timeout=10)
    except (subprocess.SubprocessError, OSError):
        return None
    if r.returncode != 0 or "Available models" not in r.stdout:
        return None
    return re.findall(r"-\s*(mannequin\S*)", r.stdout)


class PeopleGt(Node):
    def __init__(self):
        super().__init__("people_gt")
        self.pub = self.create_publisher(PoseArray, "/skyfetch/people", 5)
        self.lock = threading.Lock()
        self.names = None                 # None = never listed successfully
        self.list_t = None                # sim time of the last successful listing
        self.samples: dict = {}           # name -> (Time stamp, x, y)
        self.subs: dict = {}
        threading.Thread(target=self._list_loop, daemon=True).start()
        self.create_timer(0.05, self.publish)

    def _list_loop(self):
        while rclpy.ok():
            n = gz_names()
            if n is not None:
                with self.lock:
                    self.names, self.list_t = n, self.get_clock().now()
            time.sleep(2.0)

    def _ensure_subs(self):
        for n in self.names or []:
            if n not in self.subs:
                self.subs[n] = self.create_subscription(
                    TFMessage, f"/model/{n}/pose_static", lambda m, n=n: self.on_pose(n, m), 10)

    def on_pose(self, name, m: TFMessage):
        for tf in m.transforms:
            if tf.child_frame_id == name or tf.child_frame_id.split("::")[-1] == name:
                st = Time.from_msg(tf.header.stamp)
                with self.lock:
                    self.samples[name] = (st, tf.transform.translation.x, tf.transform.translation.y)
                return

    def publish(self):
        with self.lock:
            if self.names is None:
                return
            self._ensure_subs()
            out = PoseArray()
            out.header.frame_id = "map"
            if not self.names:
                now = self.get_clock().now()
                if self.list_t is None or (now - self.list_t).nanoseconds * 1e-9 > NOBODY_VALID_S:
                    return                                    # no recent listing: no "nobody" message
                out.header.stamp = now.to_msg()               # "nobody", from a listing <= NOBODY_VALID_S old
            else:
                if any(n not in self.samples for n in self.names):
                    return
                oldest = min(self.samples[n][0] for n in self.names)
                out.header.stamp = oldest.to_msg()
                for n in self.names:
                    p = Pose()
                    p.position.x, p.position.y = self.samples[n][1], self.samples[n][2]
                    out.poses.append(p)
        self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(PeopleGt())


if __name__ == "__main__":
    main()
