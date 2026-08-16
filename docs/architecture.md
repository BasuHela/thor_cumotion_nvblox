# Architecture

## Data flow

```
                          camera_0/depth/{image,camera_info}
 RealSense D435 ─────────────────────────────────────────────▶ nvblox_node
 (realsense2_camera_node, serial-pinned,                       (static TSDF → 3D ESDF,
  writer-side Fast-DDS large-image profile)                     maps in the `base` frame)
                                                                        │
                                          /nvblox_node/get_esdf_and_gradient (service)
                                                                        ▼
 /joint_states ─────────────────────────────────────────────▶ cuMotion action server
 (real robot, rosbag, or the bundled                          (FR3 URDF + XRDF collision
  fake joint_state_sweeper via tf_source:=sweep)               spheres; read_esdf_world:=true)
                                                                        │
                                                                        ▼
                                                       collision-free JointTrajectory plan
```

Everything runs on the Thor GPU. No node here commands a robot: nvblox has no
robot interface, and the cuMotion action server only *plans* — executing a plan
on real hardware is out of scope for this repo.

## Key frames & contracts

- **`base`** — nvblox `global_frame` / `pose_frame`. The ESDF service rejects any
  request whose `frame_id` differs, so the whole pipeline agrees on `base`.
- **`<name>_depth_optical_frame`** — the camera optical frame, placed relative to
  `base` by the static extrinsic TF (ROS optical convention: +z out of the lens).
- **ESDF mode `3d`** — required by `get_esdf_and_gradient`; the node exits if the
  service is used in 2d mode (`params/nvblox_fr3.yaml`).
- **`read_esdf_world:=true`** — cuMotion blocks in its constructor until the ESDF
  service exists, so nvblox must start first.

## The cuMotion patch

`src/isaac_ros_cumotion` tracks NVIDIA's public `release-4.5`. The FR3
planning-endpoint fixes live in `patches/isaac_ros_cumotion-fr3-endpoint-fixes.patch`
(applied by `setup.sh`):

- **ExtractTrajectoryPoints**: ceil-based sample count + explicit domain endpoint,
  so a non-integral final interval is no longer dropped (which had caused a
  retained non-zero terminal velocity → `CONTROL_FAILED`).
- **EnforceExactCSpaceEndpoint** (new): snap the final c-space waypoint to the
  exact joint goal with zeroed terminal velocity/acceleration; reject a miss
  > 0.05 rad so a gross convergence failure is surfaced rather than masked.
- Regression + unit tests.

## Robot model

`fr3_cumotion_config` generates the FR3 URDF from the `franka_description` xacro
at build time (`hand:=true ros2_control:=false with_sc:=false`). cuMotion uses:
- the **URDF** for kinematics (link frames), and
- the **XRDF** (`xrdf/fr3_hand.xrdf`) for the collision-sphere model it checks
  against the ESDF. **Visually verify the spheres against your real robot before
  trusting any plan.**

## Optional extensions (not shipped here)

These exist in the launch files but need parts outside this minimal repo:

- **MoveIt integration** — `fr3_cumotion_config/launch/fr3_cumotion_moveit.launch.py`
  wraps Franka's `moveit.launch.py` and installs cuMotion as the default MoveIt
  planner. It requires the **franka_ros2** stack (`franka_fr3_moveit_config`),
  which this repo does not include. Install franka_ros2 separately and uncomment
  the optional `exec_depend`s in `fr3_cumotion_config/package.xml`.
- **Robot segmentation** — `fr3_nvblox.launch.py robot_segmentation:=true` inserts
  the cuMotion robot segmenter so a *moving* arm is masked out of the depth before
  nvblox integrates it (otherwise the arm self-maps as an obstacle). It needs a
  live `/joint_states` + the FR3 URDF/XRDF. With a static camera and an idle arm
  you don't need it.
