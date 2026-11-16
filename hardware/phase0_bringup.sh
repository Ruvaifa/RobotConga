#!/bin/bash
# Hardware bring-up and configuration for Robot Conga (TurtleBot 4 fleet, ROS 2 Jazzy)
# Usage: ./phase0_bringup.sh [ROBOT_NAMESPACE]
# Example:
#   ./phase0_bringup.sh tb1   # Leader
#   ./phase0_bringup.sh tb2   # Follower 1
#   ./phase0_bringup.sh tb3   # Follower 2

# --- 1. Basic Network and DDS Configuration ---
# Common ROS_DOMAIN_ID for all robots in the fleet
export ROS_DOMAIN_ID=42

# Ensure FastRTPS middleware is used
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

# Point to custom FastDDS XML profile if needed
# SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# export FASTRTPS_DEFAULT_PROFILES_FILE="${SCRIPT_DIR}/fastdds.xml"

# Discovery servers: each robot runs its own (turtlebot4-setup: tb1 = ID 0, tb2 = ID 1, tb3 = ID 2).
# An entry's position in the list = that server's ID, so on tb3:
# export ROS_DISCOVERY_SERVER="<tb1_ip>:11811;<tb2_ip>:11811;127.0.0.1:11811;"
# (conga_robot_launch.py sets this per launch via discovery_servers:='...')

# --- 2. Namespace Configuration ---
# Robots: tb1 (Leader), tb2, tb3, ... (Followers). Must match the launch files (namespace_prefix / first_index).
export ROBOT_NAMESPACE="${1:-tb2}"
export ROS_NAMESPACE=$ROBOT_NAMESPACE

echo "=== Configured Robot Conga Environment ==="
echo "Robot Namespace: $ROBOT_NAMESPACE"
echo "ROS_DOMAIN_ID:   $ROS_DOMAIN_ID"
echo "RMW:             $RMW_IMPLEMENTATION"
echo "=========================================="

# --- 3. Time Synchronization ---
# Ensure Chrony NTP synchronization is active across all robots
# sudo systemctl restart chronyd
# chronyc tracking

# --- 4. Validation Commands ---
echo "Validation checks:"
echo "  1. View topics:   ros2 topic list | grep $ROBOT_NAMESPACE"
echo "  2. Check odom Hz: ros2 topic hz /$ROBOT_NAMESPACE/odom"
echo "  3. cmd_vel type:  ros2 topic info -v /$ROBOT_NAMESPACE/cmd_vel   (expect geometry_msgs/msg/TwistStamped on Jazzy)"
echo "  4. Scan front:    ros2 topic echo /$ROBOT_NAMESPACE/scan --field ranges  (hand in front -> short ranges near index for -90 deg)"
echo "  5. Teleop test:   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/$ROBOT_NAMESPACE/cmd_vel -p stamped:=true"

