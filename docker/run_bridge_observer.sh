#!/usr/bin/env bash
# Run INSIDE the container (docker/exec.sh): g1_arm_bridge as a pure OBSERVER on the real robot: output_mode none = /lowstate + Dex3 state ->
# /joint_states only. No command publisher, no action server. Foreground, stop with Ctrl-C.
# robot_description (needed for the joint limits) is taken from g1_description's Dex3 URDF via a generated params file (too long for -p).
# Extra arguments are appended to the node's --ros-args (e.g. -p hand_state_topic_left:=/lf/dex3/left/state for the simulator).
# G1_WS_DIR (default /ws) and G1_SKIP_ENV=1 exist for the laptop sim test of this script.
set -uo pipefail
WSD="${G1_WS_DIR:-/ws}"
[ "${G1_SKIP_ENV:-0}" = 1 ] || source "$WSD/docker/env_robot.sh" >/dev/null
URDF="$(ros2 pkg prefix g1_description)/share/g1_description/urdf/g1_29dof_with_hand.urdf"
PARAMS="$(mktemp /tmp/g1_observer_XXXXXX.yaml)"; trap 'rm -f "$PARAMS"' EXIT
python3 - "$URDF" "$PARAMS" <<'PY'
import sys, yaml
yaml.safe_dump({"/**": {"ros__parameters": {"robot_description": open(sys.argv[1]).read(), "output_mode": "none",
                                            "hand_state_source": "topic", "gravity_comp": False}}}, open(sys.argv[2], "w"))
PY
CMD=(ros2 run g1_arm_bridge g1_arm_bridge --ros-args --params-file "$PARAMS" "$@")
echo "+ ${CMD[*]}"
"${CMD[@]}"
