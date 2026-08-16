# QUICKSTART — cuMotion + nvblox + RealSense on Jetson AGX Thor

Goal: build a live nvblox ESDF from a RealSense D435 and have cuMotion plan
collision-free FR3 motions against it. ~30 min on a fresh Thor (excluding image
pull). Perception + planning only — no robot hardware is touched.

## 0. Prerequisites

- Jetson AGX Thor, JetPack 7.1 (L4T 38.4.0), Ubuntu 24.04.
- At least one Intel RealSense D435 on a USB 3.x port.
- Network access (to pull the Isaac ROS base image and the submodules).

## 1. Host bootstrap (once)

```bash
git clone --recurse-submodules <this-repo-url> ~/thor_cumotion_nvblox
cd ~/thor_cumotion_nvblox

sudo bash bootstrap_thor.sh    # installs the Isaac ROS 4.5 CLI + base image
./setup.sh                     # inits submodules, applies the cuMotion patch
```

If you cloned without `--recurse-submodules`, `./setup.sh` fetches them.

## 2. Enter the container

Point the Isaac ROS CLI at this repo as its workspace, then start the dev
container built from `docker/Dockerfile.thor_stack` (image key `thor_stack`):

```bash
export ISAAC_ROS_DEV_DIR=~/thor_cumotion_nvblox   # mounts to /workspaces/isaac_ros-dev
isaac-ros dev --image-key thor_stack              # build image (first time) + enter
```

Notes:
- The container config lives in `scripts/.isaac_ros_common-config` and the run
  args in `scripts/.isaac_ros_dev-dockerargs`. The dockerargs add the Thor
  `render` group (GID **993** by default) so nvblox/cuMotion can reach CUDA —
  check yours with `getent group render` and edit the GID if it differs.
- If your CLI does not expand `${ISAAC_ROS_DEV_DIR}` inside the dockerargs
  volume line, replace it there with the absolute repo path.

## 3. Build the two config packages (inside the container)

```bash
source /opt/ros/jazzy/setup.bash
cd /workspaces/isaac_ros-dev
colcon build --packages-select fr3_cumotion_config fr3_nvblox_config \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

`fr3_cumotion_config` generates the FR3 URDF from the `franka_description`
xacro at build time; `fr3_nvblox_config` installs the nvblox launch/params and
the depth emulator + fake joint source.

## 4. Sanity-check the RealSense camera

```bash
source /workspaces/isaac_ros-dev/scripts/thor_env.sh
rs-enumerate-devices -s          # note the SERIAL of your ground camera
```

Serial pinning is **mandatory** if more than one camera is attached — an
unpinned driver opens whichever it enumerates first. See
[`docs/realsense.md`](docs/realsense.md) for the extrinsic calibration and the
Fast-DDS large-image profile (already wired into the launch file).

## 5. Run — three terminals

Each terminal: `source /workspaces/isaac_ros-dev/scripts/thor_env.sh` first.

**Terminal A — perception (nvblox from the D435):**
```bash
bash scripts/bringup_nvblox.sh ground_serial:=<YOUR_SERIAL>
# no camera handy? emulate one:  bash scripts/bringup_nvblox.sh camera:=synthetic
```
Wait until the nvblox statistics settle (the map has saturated).

**Terminal B — a /joint_states source** (cuMotion needs the current pose; this
repo ships no real robot, so publish a fake sweep + TF):
```bash
ros2 launch fr3_nvblox_config fr3_nvblox.launch.py \
    camera:=synthetic tf_source:=sweep    # robot_state_publisher + joint_state_sweeper
```
(Or feed your own `/joint_states` from a bag or a real robot.)

**Terminal C — the cuMotion planner, wired to the live ESDF:**
```bash
bash scripts/bringup_cumotion.sh          # read_esdf_world:=true, waits for nvblox
```
With `read_esdf_world:=true` the action server blocks until nvblox's
`/nvblox_node/get_esdf_and_gradient` service exists, so always start nvblox
(Terminal A) first.

## 6. Verify it works

```bash
# The ESDF service is up:
ros2 service list | grep get_esdf_and_gradient
# The planner action server is up:
ros2 action list | grep -i cumotion
# nvblox is integrating frames (non-zero, climbing):
ros2 topic hz /nvblox_node/static_esdf_pointcloud
```

To *see* it, launch RViz (needs an authorized display) and add the nvblox ESDF
pointcloud plus cuMotion's published world-collision spheres — the spheres
should hug the obstacles nvblox reconstructed from the camera. Send a planning
goal to the cuMotion action server and confirm the returned trajectory routes
around them.

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| cuMotion hangs at startup | `read_esdf_world:=true` but nvblox isn't up — start Terminal A first, or pass `read_esdf_world:=false`. |
| No depth frames / dropped frames | Wrong/absent serial, or USB2 link. Pin `ground_serial:=`, use a USB3 port; the DDS large-image profile is already applied to the driver. |
| Map placed wrong | The `ground_cam_xyz/quat` extrinsic is rig-specific — recalibrate (`docs/realsense.md`). |
| `render` group / CUDA errors | Fix the GID in `scripts/.isaac_ros_dev-dockerargs` to match `getent group render`. |
| Two `/joint_states` publishers fight | Don't run the fake sweep alongside a real robot's joint source. |
