"""Run Robot Conga on real TurtleBot 4s (ROS 2 Jazzy), all nodes on ONE machine. No simulation is started.

Prerequisites: robots tb1 .. tb<N> are up (namespaced), same ROS_DOMAIN_ID, clocks
synced (chrony). Place them, measure each start pose in your world frame, then launch:

  ros2 launch robot_conga conga_hardware_launch.py num_robots:=3 delta_s:=1.0 \\
      start_poses:='0,0,0;-1,0,0;-2,0,0' cmd_vel_type:=TwistStamped

tb1 is the leader: drive it with teleop on /tb1/cmd_vel. Followers start on the path
(startup prefix), so line them up behind the leader along its heading, d apart.
The robots must not move between placement and launch: odometry is zeroed at node start.
Other names: namespace_prefix:=robot first_index:=0 -> robot0, robot1, ...
To run each robot's nodes on the robot itself, use conga_robot_launch.py instead.
"""

from launch import LaunchDescription
from launch.actions import OpaqueFunction

from robot_conga.launch_common import LAUNCH_ARGS, conga_nodes


def generate_launch_description():
    return LaunchDescription(LAUNCH_ARGS + [OpaqueFunction(function=conga_nodes)])
