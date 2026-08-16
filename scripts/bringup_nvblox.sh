#!/usr/bin/env bash
# PERCEPTION: bring up nvblox against a RealSense D435 and build a live 3D ESDF.
#
#   bash scripts/bringup_nvblox.sh                 # ground D435 (default rig)
#   bash scripts/bringup_nvblox.sh camera:=synthetic   # no camera, emulator
#
# The nvblox ESDF is served on /nvblox_node/get_esdf_and_gradient, which is what
# the cuMotion action server (bringup_cumotion.sh) reads for collision-aware
# planning.
#
# IMPORTANT, edit before first run on YOUR rig:
#   * ground_serial:=<your D435 serial>   -- serial pinning is mandatory when
#     more than one camera is attached (`rs-enumerate-devices -s`).
#   * ground_cam_xyz / ground_cam_quat    -- the base->camera extrinsic. The
#     committed values are for ONE specific rig; recalibrate for yours
#     (see docs/realsense.md).
set -eo pipefail
source /workspaces/isaac_ros-dev/scripts/thor_env.sh

exec ros2 launch fr3_nvblox_config fr3_nvblox.launch.py \
  camera:=realsense \
  realsense_rig:=ground \
  "$@"
