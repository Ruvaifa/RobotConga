"""Virtual leader for one-robot tests: publishes a scripted world-frame pose on /virtual/world_pose.

Run with a leader_node in /virtual (pose_source:=topic) so a real robot can follow it:

  ros2 run robot_conga fake_leader --ros-args -p speed:=0.1 -p move_time:=20.0 [-p radius:=1.5]

radius 0 = straight along +x from (0, 0); radius R = left circle starting at (0, 0) heading +x.
Nothing moves for start_delay seconds; after move_time the pose freezes.
"""

import math
from typing import Tuple

try:
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped

    from robot_conga.ros_common import spin
    HAS_ROS2 = True
except ImportError:
    HAS_ROS2 = False
    Node = object  # type: ignore


def fake_leader_pose(t: float, speed: float, move_time: float, radius: float,
                     start_delay: float) -> Tuple[float, float, float]:
    """(x, y, yaw) of the virtual leader t seconds after node start."""
    s = speed * min(max(t - start_delay, 0.0), move_time)
    if radius == 0.0:
        return s, 0.0, 0.0
    return radius * math.sin(s / radius), radius * (1.0 - math.cos(s / radius)), s / radius


class FakeLeader(Node):
    def __init__(self) -> None:
        super().__init__("fake_leader")
        self.speed = float(self.declare_parameter("speed", 0.1).value)
        self.move_time = float(self.declare_parameter("move_time", 20.0).value)
        self.radius = float(self.declare_parameter("radius", 0.0).value)
        self.wait = float(self.declare_parameter("start_delay", 3.0).value)
        self.pub = self.create_publisher(PoseStamped, "/virtual/world_pose", 10)
        self.t0 = self.get_clock().now()
        self.create_timer(0.05, self.tick)

    def tick(self) -> None:
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        x, y, yaw = fake_leader_pose(t, self.speed, self.move_time, self.radius, self.wait)
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pub.publish(msg)


def main(args=None) -> None:
    if not HAS_ROS2:
        raise RuntimeError("ROS 2 is required to run FakeLeader.")
    spin(FakeLeader)


if __name__ == "__main__":
    main()
