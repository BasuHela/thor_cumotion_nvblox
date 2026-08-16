# thor_cumotion_nvblox

[![GitHub repo](https://img.shields.io/badge/GitHub-BasuHela%2Fthor__cumotion__nvblox-181717?logo=github)](https://github.com/BasuHela/thor_cumotion_nvblox)
[![License: Apache 2.0](https://img.shields.io/badge/License-Apache%202.0-blue)](LICENSE)
[![Isaac ROS 4.5](https://img.shields.io/badge/Isaac%20ROS-4.5-76B900)](https://nvidia-isaac-ros.github.io/)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E)](https://docs.ros.org/en/jazzy/)
[![Platform: Jetson AGX Thor](https://img.shields.io/badge/Platform-Jetson%20AGX%20Thor-green)](https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-thor/)

Minimal, reproducible setup to run **NVIDIA Isaac ROS cuMotion + nvblox** on a
**Jetson AGX Thor** with **Intel RealSense D435** depth cameras.

nvblox fuses the RealSense depth stream into a live 3D **ESDF** (Euclidean
signed-distance field); **cuMotion** reads that ESDF and plans collision-free
motions for a **Franka Research 3 (FR3)** model — GPU-accelerated, entirely on
the Thor. This repo is **perception + planning only**: it contains no
real-robot control stack, no gripper driver, and touches no robot hardware.

> This is a distilled subset of a larger FR3 commissioning workspace. The
> RealSense serial numbers and the ground-camera extrinsic committed here are
> from **one specific rig** — you must set your own (see
> [`docs/realsense.md`](docs/realsense.md)).

## Target platform (pinned)

```
host        : NVIDIA Jetson AGX Thor (aarch64)
OS / kernel : Ubuntu 24.04, JetPack 7.1 / L4T 38.4.0
ROS         : Jazzy
Isaac ROS   : 4.5   (cuMotion backend, nvblox_ros 4.5.0)
cameras     : Intel RealSense D435  (librealsense2 2.58.1 / realsense2-camera 4.58.1)
robot model : Franka Research 3 + Franka Hand  (model only; no hardware I/O)
```

## What's in here

| Path | What it is |
|---|---|
| `docker/Dockerfile.thor_stack` | Isaac ROS 4.5 image + cuMotion + nvblox + RealSense (perception/planning only) |
| `scripts/.isaac_ros_*` | Isaac ROS CLI container config + run args |
| `src/fr3_cumotion_config` | cuMotion config for the FR3: URDF (xacro-generated), XRDF collision spheres, launch |
| `src/fr3_nvblox_config` | nvblox bringup: RealSense driver wiring, depth emulator, nvblox params, ESDF |
| `src/isaac_ros_cumotion` | **submodule** → NVIDIA upstream (release-4.5), + `patches/` FR3 endpoint fixes |
| `src/isaac_ros_nvblox` | **submodule** → NVIDIA upstream (release-4.5) |
| `src/franka_description` | **submodule** → Franka upstream (FR3 URDF/meshes for the robot model) |
| `patches/` | Local cuMotion planning-endpoint fixes, applied by `setup.sh` |
| `scripts/bringup_*.sh` | One-line perception (nvblox) and planning (cuMotion) launchers |
| `docs/` | RealSense bring-up notes and the pipeline architecture |

## Quick start

```bash
sudo bash bootstrap_thor.sh     # host, once: install Isaac ROS 4.5 CLI + base image
./setup.sh                      # fetch pinned submodules + apply the cuMotion patch
# ...then build + run inside the container — see QUICKSTART.md
```

Full step-by-step (build, RealSense checks, three-terminal run, RViz
verification) is in **[QUICKSTART.md](QUICKSTART.md)**.

## How the pieces connect

```
 RealSense D435 ──depth──▶ nvblox_node ──ESDF service──▶ cuMotion action server ──▶ collision-free plan
 (realsense2_camera)      (3D TSDF→ESDF)  get_esdf_and_gradient   (FR3 URDF+XRDF)      (JointTrajectory)
                                                  ▲
                                          /joint_states (real robot, bag, or the
                                           bundled fake joint_state_sweeper)
```

See [`docs/architecture.md`](docs/architecture.md) for the data flow, frames,
and the optional MoveIt / robot-segmentation extensions.

## Licensing & provenance

Original config packages, scripts, and docs here are **Apache-2.0**
(see `LICENSE`). `isaac_ros_cumotion`, `isaac_ros_nvblox`, and
`franka_description` are third-party upstreams pulled as pinned submodules under
their own licenses. The cuMotion patch in `patches/` is a diff against NVIDIA's
`release-4.5` and inherits its license.
