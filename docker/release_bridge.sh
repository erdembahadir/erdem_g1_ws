#!/usr/bin/env bash
# Orin-local stop, run INSIDE the container:   /ws/docker/release_bridge.sh      (from the Orin host: sudo ./docker/exec.sh /ws/docker/release_bridge.sh)
# Calls /g1_arm_bridge/release over local DDS: no laptop, zenoh or heartbeat needed. NOT an instant stop: the bridge first does its safe
# return (shoulders out, joints back, <= 0.5 rad/s), then ramps kp down over 3 s. For damping at once: Ctrl-C twice in the bridge's terminal.
# G1_SKIP_ENV=1 exists for tests on the laptop.
set -uo pipefail
[ "${G1_SKIP_ENV:-0}" = 1 ] || source "$(dirname "${BASH_SOURCE[0]}")/env_robot.sh" >/dev/null
OUT="$(timeout 10 ros2 service call /g1_arm_bridge/release std_srvs/srv/Trigger 2>&1)"
case "$OUT" in
  *"success=True"*) echo "release accepted: ${OUT##*message=}" ;;
  *STOPPED*) echo "bridge is STOPPED (remote e-stop): already damped, nothing to release" ;;
  *) echo "RELEASE FAILED (is the bridge running?). Use Ctrl-C in its terminal or the power switch." >&2; echo "$OUT" >&2; exit 1 ;;
esac
