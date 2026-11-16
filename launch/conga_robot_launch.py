"""Robot Conga nodes for ONE robot, run on that robot (ROS 2 Jazzy). One command per robot:

  # one robot following a virtual leader (straight; radius:=1.5 for a left circle)
  ros2 launch robot_conga conga_robot_launch.py role:=virtual_test robot:=tb2

  # leader (drive it with teleop on /tb1/cmd_vel)
  ros2 launch robot_conga conga_robot_launch.py role:=leader robot:=tb1 num_robots:=3

  # followers, lined up behind the leader along -x
  ros2 launch robot_conga conga_robot_launch.py role:=follower robot:=tb2 follower_index:=1 start_x:=-1.0 \\
      discovery_servers:='<tb1_ip>:11811;127.0.0.1:11811;'
  ros2 launch robot_conga conga_robot_launch.py role:=follower robot:=tb3 follower_index:=2 start_x:=-2.0 \\
      discovery_servers:='<tb1_ip>:11811;<tb2_ip>:11811;127.0.0.1:11811;'

record:=true writes a rosbag to ~/conga_runs/<robot>_<role>_<YYYYmmdd_HHMMSS>.
"""

import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch_ros.actions import Node

from robot_conga.launch_common import ROLES, bag_output_dir, bag_topics, discovery_servers, static_tf_arguments

ARGS = [
    ("role", "follower", "leader | follower | virtual_test"),
    ("robot", "tb2", "This robot's namespace, e.g. tb1"),
    ("follower_index", "1", "Position in the line (1 = right behind the leader)"),
    ("num_robots", "3", "Robots in the line, leader included (leader role)"),
    ("delta_s", "1.0", "Inter-robot spacing along the path (m)"),
    ("start_x", "0.0", "World start pose x (m)"),
    ("start_y", "0.0", "World start pose y (m)"),
    ("start_yaw_deg", "0.0", "World start heading (deg)"),
    ("cmd_vel_type", "TwistStamped", "Twist | TwistStamped"),
    ("discovery_servers", "", "ROS_DISCOVERY_SERVER for every process started here; empty = keep the environment"),
    ("record", "false", "true: ros2 bag record into ~/conga_runs/"),
    ("lambda1", "4.5", "Follower gain"),
    ("lambda2", "7.5", "Follower gain"),
    ("lambda3", "2.5", "Follower gain"),
    ("watchdog_timeout", "0.2", "Follower stops if pose / leader state is older (s)"),
    ("scan_front_angle_deg", "-90.0", "Robot front in the lidar frame (deg)"),
    ("use_estop", "true", "Lidar e-stop"),
    ("speed", "0.1", "virtual_test: leader speed (m/s)"),
    ("move_time", "20.0", "virtual_test: leader drive time (s)"),
    ("radius", "0.0", "virtual_test: 0 = straight, R = left circle"),
]


def robot_nodes(context) -> list:
    arg = lambda name: context.launch_configurations[name]  # noqa: E731
    role, robot = arg("role"), arg("robot")
    if role not in ROLES:
        raise ValueError(f"role must be one of {ROLES}, got {role!r}")
    d = float(arg("delta_s"))
    servers = discovery_servers(arg("discovery_servers"))

    actions = [SetEnvironmentVariable("ROS_DISCOVERY_SERVER", servers)] if servers else []
    if role == "virtual_test":
        x, y, yaw = -d, 0.0, 0.0
    else:
        x, y, yaw = float(arg("start_x")), float(arg("start_y")), math.radians(float(arg("start_yaw_deg")))
    actions.append(Node(package="tf2_ros", executable="static_transform_publisher",
                        name=f"world_to_{robot}_odom", arguments=static_tf_arguments(x, y, yaw, f"{robot}/odom")))

    follower = Node(
        package="robot_conga", executable="follower_node", name="follower_node", namespace=robot, output="screen",
        parameters=[{
            "follower_index": 1 if role == "virtual_test" else int(arg("follower_index")),
            "delta_s": d,
            "cmd_vel_type": arg("cmd_vel_type"),
            "lambda1": float(arg("lambda1")),
            "lambda2": float(arg("lambda2")),
            "lambda3": float(arg("lambda3")),
            "watchdog_timeout": float(arg("watchdog_timeout")),
            "scan_front_angle_deg": float(arg("scan_front_angle_deg")),
            "use_estop": arg("use_estop") == "true",
        }],
    )
    if role == "leader":
        actions.append(Node(package="robot_conga", executable="leader_node", name="leader_node", namespace=robot,
                            output="screen", parameters=[{"pose_source": "odom", "num_robots": int(arg("num_robots")),
                                                          "delta_s": d}]))
    elif role == "follower":
        actions.append(follower)
    else:
        actions += [
            Node(package="robot_conga", executable="leader_node", name="leader_node", namespace="virtual",
                 output="screen", parameters=[{"pose_source": "topic", "num_robots": 2, "delta_s": d}]),
            follower,
            TimerAction(period=5.0, actions=[Node(
                package="robot_conga", executable="fake_leader", name="fake_leader", output="screen",
                parameters=[{"speed": float(arg("speed")), "move_time": float(arg("move_time")),
                             "radius": float(arg("radius"))}])]),
        ]

    if arg("record") == "true":
        actions.append(ExecuteProcess(
            cmd=["ros2", "bag", "record", "-o", bag_output_dir(robot, role)] + bag_topics(robot, role),
            output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=desc) for name, default, desc in ARGS]
        + [OpaqueFunction(function=robot_nodes)]
    )
