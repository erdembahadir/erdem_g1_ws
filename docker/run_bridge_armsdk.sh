#!/usr/bin/env bash
# Run INSIDE the container: g1_arm_bridge with output_mode arm_sdk. The mode argument is REQUIRED, there is no default:
#   /ws/docker/run_bridge_armsdk.sh dry    publishes /arm_sdk_dryrun only: /arm_sdk gets no publisher, the robot cannot move
#   /ws/docker/run_bridge_armsdk.sh live   publishes /arm_sdk: THE ROBOT CAN MOVE (asks for confirmation)
# Nothing is published until `ros2 service call /g1_arm_bridge/engage std_srvs/srv/Trigger`. Hands are disabled (no /dex3 publishers).
# Ctrl-C releases (shoulders out, joints back to the engage pose, then the weight ramps down); Ctrl-C twice ramps down at once. Do not close the terminal.
# Extra arguments are appended to --ros-args. G1_WS_DIR (default /ws) and G1_SKIP_ENV=1 exist for tests on the laptop.
set -uo pipefail
case "${1:-}" in dry) DRY=true ;; live) DRY=false ;; *) echo "usage: $0 dry|live" >&2; exit 2 ;; esac
shift
if [ "$DRY" = false ]; then
  read -r -p "LIVE: /arm_sdk will be published and the robot can move. Type 'live' to continue: " a; [ "$a" = live ] || { echo "aborted"; exit 1; }
fi
WSD="${G1_WS_DIR:-/ws}"
[ "${G1_SKIP_ENV:-0}" = 1 ] || source "$WSD/docker/env_robot.sh" >/dev/null
URDF="$(ros2 pkg prefix g1_description)/share/g1_description/urdf/g1_29dof_with_hand.urdf"
PARAMS="$(mktemp /tmp/g1_armsdk_XXXXXX.yaml)"; trap 'rm -f "$PARAMS"' EXIT
trap '' INT   # the shell waits for the node, which handles Ctrl-C itself
python3 - "$URDF" "$PARAMS" "$DRY" <<'PY'
import sys, yaml
yaml.safe_dump({"/**": {"ros__parameters": {"robot_description": open(sys.argv[1]).read(), "output_mode": "arm_sdk", "dry_run": sys.argv[3] == "true",
                                            "auto_engage": False, "hands_enabled": False, "hand_state_source": "topic", "gravity_comp": False}}}, open(sys.argv[2], "w"))
PY
BIN="$(ros2 pkg prefix g1_arm_bridge)/lib/g1_arm_bridge/g1_arm_bridge"
CMD=("$BIN" --ros-args --params-file "$PARAMS" "$@")
echo "+ ${CMD[*]}"
( trap - INT; exec "${CMD[@]}" )
