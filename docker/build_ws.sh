#!/usr/bin/env bash
# Run INSIDE the container:  /ws/docker/build_ws.sh
# Imports only unitree_ros2 (public repo, exact commit from deps_orin.repos) and builds g1_arm_bridge + g1_description.
set -euo pipefail
cd /ws
set +u   # ROS setup files use unset variables
source /opt/ros/jazzy/setup.bash
set -u
mkdir -p src/third_party
echo "+ vcs import < docker/deps_orin.repos"
vcs import < docker/deps_orin.repos
echo "+ colcon build --symlink-install --packages-up-to g1_arm_bridge g1_description"
colcon build --symlink-install --packages-up-to g1_arm_bridge g1_description
