#!/usr/bin/env bash
# Run INSIDE the container: g1_arm_bridge, output_mode lowcmd, REAL profile (path B: robot SUSPENDED, in debug mode). The mode argument is
# REQUIRED, there is no default:
#   /ws/docker/run_bridge_lowcmd.sh dry    publishes /lowcmd_dryrun only; starts even though the onboard controller owns /lowcmd (and says so)
#   /ws/docker/run_bridge_lowcmd.sh live   publishes /lowcmd: THE ROBOT MOVES. Asks first. Starts only after /lowcmd has been SILENT for 1.5 s
#                                          (message flow; idle publisher endpoints are ignored); a later foreign message means damping + exit.
# Nothing is published until `ros2 service call /g1_arm_bridge/engage std_srvs/srv/Trigger`, which needs the operator heartbeat (started by
# real.launch.py). Heartbeat lost for 1 s: holds until it returns and engage is called again. Local stop: /ws/docker/release_bridge.sh
# REMOTE E-STOP: L2+B -> damping, STOPPED latched until the bridge is restarted (check the bits first: scripts/tools/g1_remote_monitor.py).
# Hands disabled. Gravity compensation: ARM joints only (the robot hangs by the torso, so the pelvis-fixed model is wrong for the waist, which
# PD holds), model = the Dex3 URDF, and it starts at scale 0.0 = OFF. While holding still, in another shell of the container:
#   ros2 param set /g1_arm_bridge gravity_comp_scale 0.5      (ramped over 2 s; compare first with scripts/tools/g1_gravity_check_real.py)
# Damping (kp 0): arm joints kd 8.0 (a raised arm drops slowly), legs and waist kd 1.0. An arm joint > 0.25 rad off its command for 0.2 s:
# TRACKING_ABORT (hold, until ~/engage or ~/release).
# Release / Ctrl-C once (safe return): shoulders roll out to 0.85 rad, the other joints go back to the engage pose (pitch after yaw/elbow/wrists), then kp
# ramps to 0 over 3 s and the arms sink on the damping kd; they are never driven back to the body. Ctrl-C twice: damping at once. Do NOT close the terminal or kill -9: the motors
# keep the last command they received.
# Extra arguments are appended to --ros-args. G1_WS_DIR (default /ws) and G1_SKIP_ENV=1 exist for tests on the laptop.
set -uo pipefail
case "${1:-}" in dry) DRY=true ;; live) DRY=false ;; *) echo "usage: $0 dry|live" >&2; exit 2 ;; esac
shift
if [ "$DRY" = false ]; then
  echo "LIVE: /lowcmd will command ALL body motors. The robot must be SUSPENDED, in debug mode, people clear, remote in hand, a person at the power switch. Stop with L2+B (the bridge's own e-stop: damping)."
  read -r -p "Type 'live' to continue: " a; [ "$a" = live ] || { echo "aborted"; exit 1; }
fi
WSD="${G1_WS_DIR:-/ws}"
[ "${G1_SKIP_ENV:-0}" = 1 ] || source "$WSD/docker/env_robot.sh" >/dev/null
URDF="$(ros2 pkg prefix g1_description)/share/g1_description/urdf/g1_29dof_with_hand.urdf"
PARAMS="$(mktemp /tmp/g1_lowcmd_XXXXXX.yaml)"; trap 'rm -f "$PARAMS"' EXIT
trap '' INT   # the shell waits for the node, which handles Ctrl-C itself
python3 - "$URDF" "$PARAMS" "$DRY" <<'PY'
import sys, yaml
yaml.safe_dump({"/**": {"ros__parameters": {"robot_description": open(sys.argv[1]).read(), "output_mode": "lowcmd", "lowcmd_profile": "real",
                                            "dry_run": sys.argv[3] == "true", "auto_engage": False, "hands_enabled": False,
                                            "hand_state_source": "topic", "gravity_comp": True, "gravity_comp_scale": 0.0,
                                            "gravity_comp_waist": False, "gravity_model_description": "",
                                            "damping_kd": 1.0, "arm_damping_kd": 8.0, "tracking_error_limit": 0.25, "tracking_error_time": 0.2}}}, open(sys.argv[2], "w"))
PY
BIN="$(ros2 pkg prefix g1_arm_bridge)/lib/g1_arm_bridge/g1_arm_bridge"
CMD=("$BIN" --ros-args --params-file "$PARAMS" "$@")
echo "+ ${CMD[*]}"
# G1_PIDFILE / G1_LOG (set by g1_up.sh): the node's pid for g1_down.sh, and a copy of its output
( trap - INT; [ -z "${G1_PIDFILE:-}" ] || echo "$BASHPID" > "$G1_PIDFILE"
  if [ -n "${G1_LOG:-}" ]; then exec "${CMD[@]}" > >(tee -ia "$G1_LOG") 2>&1; else exec "${CMD[@]}"; fi )
