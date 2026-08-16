#!/usr/bin/env bash
# Host-side, run ONCE on a fresh Jetson AGX Thor: install the Isaac ROS 4.5 CLI
# and pull the base container image. Everything else happens inside the
# container (see setup.sh + QUICKSTART.md).
set -euo pipefail

if [[ "${EUID}" -ne 0 ]]; then
  echo "Run with sudo:  sudo bash bootstrap_thor.sh" >&2
  exit 1
fi

export DEBIAN_FRONTEND=noninteractive

apt-get update
apt-get install -y ca-certificates curl gnupg locales software-properties-common

locale-gen en_US en_US.UTF-8
update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
add-apt-repository -y universe

curl -fsSL https://isaac.download.nvidia.com/isaac-ros/repos.key \
  | gpg --dearmor --yes -o /usr/share/keyrings/nvidia-isaac-ros.gpg

printf '%s\n' \
  'deb [signed-by=/usr/share/keyrings/nvidia-isaac-ros.gpg] https://isaac.download.nvidia.com/isaac-ros/release-4.5 noble-jetpack main' \
  > /etc/apt/sources.list.d/nvidia-isaac-ros.list

apt-get update
apt-get install -y isaac-ros-cli

isaac-ros init docker --yes

echo
echo "Isaac ROS 4.5 CLI bootstrap complete."
isaac-ros status
