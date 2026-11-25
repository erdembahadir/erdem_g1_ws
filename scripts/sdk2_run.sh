#!/usr/bin/env bash
# Run a unitree_sdk2 (C++) binary with the SDK's bundled libddsc/libddscxx taking priority, for that process only.
# Needed inside g1_shell.sh because sourcing ROS puts /opt/ros/jazzy/lib first and the bundled libddscxx crashes against it.
# Usage: sdk2_run.sh <binary> [args...]
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ -d /opt/unitree_robotics/lib ]; then L=/opt/unitree_robotics/lib; else L="$WS/deps/unitree_sdk2/thirdparty/lib/x86_64"; fi
export LD_LIBRARY_PATH="$L${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec "$@"
