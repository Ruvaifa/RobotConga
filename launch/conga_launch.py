"""Robot Conga in Ignition Gazebo (Fortress) with TurtleBot 4 on ROS 2 Humble.

Starts the turtlebot4_ignition_bringup world, spawns tb1 .. tb<N> at their start poses,
and runs the same Conga nodes as conga_hardware_launch.py (with use_sim_time).

  ros2 launch robot_conga conga_launch.py num_robots:=3 delta_s:=1.0 cmd_vel_type:=Twist

(Humble / Ignition simulates Twist; the real robots run Jazzy with TwistStamped.)

Drive the leader:  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \\
                       -r cmd_vel:=/tb1/cmd_vel
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetLaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from robot_conga.launch_common import LAUNCH_ARGS, conga_nodes, robot_names, start_poses

IGN_LAUNCH = FindPackageShare("turtlebot4_ignition_bringup")


def spawn_robots(context):
    arg = lambda name: context.launch_configurations[name]  # noqa: E731
    n, d = int(arg("num_robots")), float(arg("delta_s"))
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([IGN_LAUNCH, "launch", "turtlebot4_spawn.launch.py"])),
            launch_arguments={"namespace": ns, "x": str(x), "y": str(y), "z": "0.0",
                              "yaw": str(yaw), "model": arg("model")}.items(),
        )
        for ns, (x, y, yaw) in zip(robot_names(context), start_poses(arg("start_poses"), n, d))
    ]


def generate_launch_description():
    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([IGN_LAUNCH, "launch", "ignition.launch.py"])),
        launch_arguments={"world": LaunchConfiguration("world"), "model": LaunchConfiguration("model")}.items(),
    )
    return LaunchDescription(LAUNCH_ARGS + [
        DeclareLaunchArgument("world", default_value="warehouse"),
        DeclareLaunchArgument("model", default_value="lite", choices=["standard", "lite"]),
        SetLaunchConfiguration("use_sim_time", "true"),
        world,
        OpaqueFunction(function=spawn_robots),
        OpaqueFunction(function=conga_nodes),
    ])
