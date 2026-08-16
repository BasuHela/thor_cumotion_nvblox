#!/usr/bin/env bash
# PLANNING: start the cuMotion action server and wire it to the live nvblox ESDF.
#
#   bash scripts/bringup_cumotion.sh                 # plan against the nvblox ESDF
#   bash scripts/bringup_cumotion.sh read_esdf_world:=false   # planner only
#
# This starts the STANDALONE cuMotion action server for the FR3 model (URDF +
# XRDF from fr3_cumotion_config) -- no MoveIt and no franka_ros2. With
# read_esdf_world:=true it blocks in its constructor until nvblox's
# /nvblox_node/get_esdf_and_gradient service exists, so start nvblox FIRST
# (scripts/bringup_nvblox.sh).
#
# cuMotion needs a /joint_states stream to know the current robot pose. This
# repo ships no real robot; publish a fake one in a third terminal with:
#
#   source /workspaces/isaac_ros-dev/scripts/thor_env.sh
#   # robot_state_publisher (for TF) + a slow joint sweep on /joint_states:
#   ros2 launch fr3_nvblox_config fr3_nvblox.launch.py \
#       camera:=synthetic tf_source:=sweep    # (or feed your own /joint_states)
#
# See QUICKSTART.md for the full three-terminal sequence and an RViz check of
# the published collision spheres.
set -eo pipefail
source /workspaces/isaac_ros-dev/scripts/thor_env.sh

exec ros2 launch fr3_cumotion_config fr3_cumotion.launch.py \
  read_esdf_world:=true \
  "$@"
