#!/usr/bin/env bash
# Host-side workspace setup: fetch the pinned upstream sources (submodules) and
# apply the local cuMotion patch. Non-destructive. Run from the repo root AFTER
# `sudo bash bootstrap_thor.sh`.
#
#   ./setup.sh
#
# Then build inside the Isaac ROS container (see the printout / QUICKSTART.md).
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$REPO_ROOT"

if [[ ! -f .gitmodules ]]; then
  echo "ERROR: run from the repository root (missing .gitmodules)." >&2
  exit 1
fi

echo "==> Fetching pinned upstream sources (git submodules)..."
git submodule sync --recursive
git submodule update --init --recursive

# --- Apply the local cuMotion FR3 endpoint patch -----------------------------
# The isaac_ros_cumotion submodule is pinned to the clean NVIDIA release-4.5
# base commit; the FR3 planning-endpoint fixes live as a patch so the submodule
# can track a PUBLIC upstream commit (the private fork is not shared).
CUMOTION=src/isaac_ros_cumotion
PATCH="$REPO_ROOT/patches/isaac_ros_cumotion-fr3-endpoint-fixes.patch"
if [[ -d "$CUMOTION" && -f "$PATCH" ]]; then
  if git -C "$CUMOTION" apply --check "$PATCH" 2>/dev/null; then
    git -C "$CUMOTION" apply "$PATCH"
    echo "    - applied $(basename "$PATCH")"
  elif git -C "$CUMOTION" apply --reverse --check "$PATCH" 2>/dev/null; then
    echo "    - cuMotion patch already applied; skipping"
  else
    echo "    ! could not apply the cuMotion patch cleanly." >&2
    echo "      Check src/isaac_ros_cumotion is at the pinned base commit." >&2
  fi
fi

cat <<'EOF'

==> Host-side setup complete.

Next, build the two config packages INSIDE the Isaac ROS container. Point the
Isaac ROS CLI's workspace at this repo (ISAAC_ROS_DEV_DIR), then:

  isaac-ros dev            # enter the container

  # inside the container:
  source /opt/ros/jazzy/setup.bash
  cd /workspaces/isaac_ros-dev
  colcon build --packages-select fr3_cumotion_config fr3_nvblox_config \
    --cmake-args -DCMAKE_BUILD_TYPE=Release

Then follow QUICKSTART.md to run nvblox (RealSense) + the cuMotion planner.
EOF
