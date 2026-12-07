#!/usr/bin/env bash
# Run INSIDE the container:  /ws/docker/build_ws.sh
# Imports only unitree_ros2 (public repo, exact commit from deps_orin.repos) and builds g1_arm_bridge + g1_description (+ unitree_api for scripts/tools/g1_motion_switcher.py).
set -euo pipefail
cd /ws
set +u   # ROS setup files use unset variables
source /opt/ros/jazzy/setup.bash
set -u
mkdir -p src/third_party
# skip the import (needs github.com) when the checkout is already at the pinned commit
PIN="$(awk '$1=="version:"{print $2}' docker/deps_orin.repos)"
if [ "$(git -C src/third_party/unitree_ros2 rev-parse HEAD 2>/dev/null)" = "$PIN" ]; then
  echo "src/third_party/unitree_ros2 already at $PIN: no import"
else
  echo "+ vcs import < docker/deps_orin.repos"
  vcs import < docker/deps_orin.repos
fi
echo "+ colcon build --symlink-install --packages-up-to g1_arm_bridge g1_description unitree_api"
colcon build --symlink-install --packages-up-to g1_arm_bridge g1_description unitree_api
