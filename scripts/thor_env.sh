#!/usr/bin/env bash
# Source this INSIDE the Isaac ROS dev container before launching anything.
#
#   source /workspaces/isaac_ros-dev/scripts/thor_env.sh
#
# It sources ROS + the colcon overlay built from src/, and sets the DDS/RMW
# environment the RealSense + nvblox pipeline was validated with.

# ROS base + this workspace's overlay.
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
WS=/workspaces/isaac_ros-dev
if [ -f "$WS/install/setup.bash" ]; then
  source "$WS/install/setup.bash"
else
  echo "WARN: $WS/install/setup.bash not found -- build the workspace first" >&2
  echo "      (see QUICKSTART.md step 3: colcon build)" >&2
fi

# CycloneDDS gives the most stable dual-camera 30 Hz streams on Thor. The
# Fast DDS large-image XML profile (config/fastdds_large_image.xml) is applied
# PER-NODE by the launch files, so do NOT export FASTRTPS_DEFAULT_PROFILES_FILE
# globally here -- fr3_nvblox.launch.py scopes it to the camera process itself.
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}

# Keep discovery on the local host unless you deliberately go multi-machine.
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}

echo "thor_cumotion_nvblox env: ROS_DISTRO=${ROS_DISTRO:-jazzy} RMW=${RMW_IMPLEMENTATION} DOMAIN=${ROS_DOMAIN_ID}"
