"""Launch helpers shared by the simulation, single-machine hardware and per-robot launch files.

Robots are named <namespace_prefix><first_index + i>: tb1 (leader), tb2, tb3, ... by default.
The pure functions (no launch imports) are unit-tested in test/test_launch_common.py.
"""

import math
import os
import time
from typing import List, Optional, Tuple

try:
    from launch.actions import DeclareLaunchArgument
    from launch_ros.actions import Node
    HAS_LAUNCH = True
except ImportError:  # unit tests run without ROS 2
    HAS_LAUNCH = False

ROLES = ("leader", "follower", "virtual_test")
LEADER_ROBOT = "tb1"


def robot_name(prefix: str, first_index: int, i: int) -> str:
    """Namespace of the i-th robot in the line (i = 0 is the leader)."""
    return f"{prefix}{first_index + i}"


def start_poses(spec: str, num_robots: int, delta_s: float) -> List[Tuple[float, float, float]]:
    """Parse 'x,y,yaw_deg;...' into (x, y, yaw_rad); default is a line behind the leader along -x."""
    if not spec.strip():
        return [(-i * delta_s, 0.0, 0.0) for i in range(num_robots)]
    poses = []
    for item in spec.split(";"):
        x, y, yaw_deg = (float(v) for v in item.split(","))
        poses.append((x, y, math.radians(yaw_deg)))
    if len(poses) != num_robots:
        raise ValueError(f"start_poses has {len(poses)} entries, expected {num_robots}")
    return poses


def discovery_servers(spec: str) -> Optional[str]:
    """Validate a ROS_DISCOVERY_SERVER string; None if empty (leave the environment alone).

    Entry position = server ID, so empty entries are kept: ';127.0.0.1:11811' is ID 1 only.
    """
    spec = spec.strip()
    if not spec:
        return None
    for entry in spec.split(";"):
        if not entry:
            continue
        host, sep, port = entry.rpartition(":")
        if not sep or not host or not port.isdigit():
            raise ValueError(f"discovery_servers entry {entry!r} is not host:port")
    return spec


def static_tf_arguments(x: float, y: float, yaw: float, child_frame: str) -> List[str]:
    """static_transform_publisher arguments for world -> child_frame (yaw in rad)."""
    return ["--x", str(x), "--y", str(y), "--yaw", str(yaw), "--frame-id", "world", "--child-frame-id", child_frame]


def bag_output_dir(robot: str, role: str, stamp: Optional[float] = None) -> str:
    """~/conga_runs/<robot>_<role>_<YYYYmmdd_HHMMSS>."""
    when = time.strftime("%Y%m%d_%H%M%S", time.localtime(stamp))
    return os.path.join(os.path.expanduser("~"), "conga_runs", f"{robot}_{role}_{when}")


def bag_topics(robot: str, role: str) -> List[str]:
    leader = "virtual" if role == "virtual_test" else LEADER_ROBOT
    topics = [f"/{robot}/conga/pose", f"/{robot}/conga/reference", f"/{leader}/conga/pose", "/conga/leader_state"]
    return list(dict.fromkeys(topics))  # leader robot: its pose topic appears once


if HAS_LAUNCH:
    LAUNCH_ARGS = [
        DeclareLaunchArgument("num_robots", default_value="3", description="Robots in the line, leader first"),
        DeclareLaunchArgument("namespace_prefix", default_value="tb", description="Robot namespace prefix"),
        DeclareLaunchArgument("first_index", default_value="1",
                              description="Index of the leader: tb1 (leader), tb2, ..."),
        DeclareLaunchArgument("delta_s", default_value="1.0", description="Inter-robot spacing along the path (m)"),
        DeclareLaunchArgument("cmd_vel_type", default_value="TwistStamped", choices=["Twist", "TwistStamped"],
                              description="TwistStamped on Jazzy, Twist on Humble (ros2 topic info -v /tb2/cmd_vel)"),
        DeclareLaunchArgument("pose_source", default_value="odom", choices=["odom", "topic"],
                              description="odom + static world-><robot>/odom TF, or a world-frame PoseStamped topic"),
        DeclareLaunchArgument("start_poses", default_value="",
                              description="World start poses 'x,y,yaw_deg;x,y,yaw_deg;...' leader first; "
                                          "default: lined up along -x at spacing delta_s"),
        DeclareLaunchArgument("use_estop", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("log", default_value="true", choices=["true", "false"], description="Run the CSV logger"),
        DeclareLaunchArgument("use_sim_time", default_value="false", choices=["true", "false"]),
    ]


def robot_names(context) -> List[str]:
    arg = lambda name: context.launch_configurations[name]  # noqa: E731
    return [robot_name(arg("namespace_prefix"), int(arg("first_index")), i) for i in range(int(arg("num_robots")))]


def conga_nodes(context) -> list:
    """Leader + followers + static TFs (+ logger) for all robots, from the resolved launch arguments."""
    arg = lambda name: context.launch_configurations[name]  # noqa: E731
    n = int(arg("num_robots"))
    d = float(arg("delta_s"))
    poses = start_poses(arg("start_poses"), n, d)
    sim_time = arg("use_sim_time") == "true"
    common = {
        "num_robots": n,
        "delta_s": d,
        "cmd_vel_type": arg("cmd_vel_type"),
        "pose_source": arg("pose_source"),
        "use_sim_time": sim_time,
    }
    actions = []
    for i, (ns, (x, y, yaw)) in enumerate(zip(robot_names(context), poses)):
        if arg("pose_source") == "odom":
            actions.append(Node(
                package="tf2_ros", executable="static_transform_publisher", name=f"world_to_{ns}_odom",
                arguments=static_tf_arguments(x, y, yaw, f"{ns}/odom"),
                parameters=[{"use_sim_time": sim_time}],
            ))
        if i == 0:
            actions.append(Node(package="robot_conga", executable="leader_node", name="leader_node",
                                namespace=ns, parameters=[common], output="screen"))
        else:
            actions.append(Node(
                package="robot_conga", executable="follower_node", name="follower_node", namespace=ns,
                parameters=[{**common, "follower_index": i, "use_estop": arg("use_estop") == "true"}],
                output="screen",
            ))
    if arg("log") == "true":
        actions.append(Node(package="robot_conga", executable="logger_node", name="conga_logger",
                            parameters=[{"num_robots": n, "namespace_prefix": arg("namespace_prefix"),
                                         "first_index": int(arg("first_index")),
                                         "cmd_vel_type": arg("cmd_vel_type"), "use_sim_time": sim_time}],
                            output="screen"))
    return actions
