#!/bin/bash
# Isaac ROS container entrypoint addition.
#
# workspace-entrypoint.sh switches from root to the workspace user with gosu.
# Make the render-device group a real user membership so the handoff keeps it,
# otherwise the unprivileged user loses access to the Thor CUDA render nodes.
if getent group render >/dev/null 2>&1; then
  adduser "${USERNAME}" render >/dev/null
fi
