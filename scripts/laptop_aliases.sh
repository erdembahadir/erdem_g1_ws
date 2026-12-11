# Sourced by the control shell of scripts/g1_laptop_up.sh (inside g1_shell). Functions, so they also work in scripted shells.
_g1_trigger() { timeout 15 ros2 service call "/g1_arm_bridge/$1" std_srvs/srv/Trigger | tail -1; }
g1_engage()  { _g1_trigger engage; }
g1_release() {   # MOVES: back to the engage pose
  echo "release MOVES the arms back to the engage pose (unchecked path; after --ready it hits the hips). Safe end instead: L2+B."
  local a; read -r -p "Return move anyway? [y/N] " a; [ "$a" = y ] || { echo "nothing sent"; return 1; }; _g1_trigger release
}
g1_diag() {
  timeout 8 ros2 topic echo --once /g1_arm_bridge/diagnostics | awk '/key:/{k=$3} /value:/{v=$2; gsub(/\x27/,"",v); if (k ~ /^(state|dry_run|active_controllers|heartbeat_age_s|gravity_comp_scale|remote_data|max_error_rad)$/) print "  " k ": " v}'
}
g1_pose()  { python3 "$G1_WS/scripts/tools/g1_pose_goal.py" "$@"; }
g1_joint() { python3 "$G1_WS/scripts/tools/g1_single_joint_move.py" "$@"; }
g1_gscale() {   # g1_gscale 0.5   (0.0..1.0; the bridge ramps it and refuses during a trajectory)
  [[ "${1:-}" =~ ^(0(\.[0-9]+)?|1(\.0+)?)$ ]] || { echo "usage: g1_gscale <0.0..1.0>" >&2; return 2; }
  local v="$1"; [[ "$v" == *.* ]] || v="$v.0"
  timeout 15 ros2 service call /g1_arm_bridge/set_parameters rcl_interfaces/srv/SetParameters "{parameters: [{name: gravity_comp_scale, value: {type: 3, double_value: $v}}]}" | tail -2
}
g1_mode() {   # runs on the Orin over the SSH master socket (asks the sudo password): g1_mode silence|status|check|release --robot-supported|restore
  case "${1:-}" in silence|status|check|restore) [ $# -eq 1 ] ;; release) [ "${2:-}" = --robot-supported ] && [ $# -eq 2 ] ;; *) false ;; esac ||
    { echo "usage: g1_mode silence|status|check|release --robot-supported|restore" >&2; return 2; }
  ssh -t -S "$HOME/.ssh/g1-orin.sock" unitree@192.168.1.164 "cd ~/erdem_g1_ws && sudo ./docker/g1_tool.sh mode $*"
}
g1_help() { echo "g1_engage  g1_release  g1_diag  g1_pose --arm left|right ...  g1_joint --joint <j> --deg <d> [--stay]  g1_gscale <x>  g1_mode <cmd>   (exit: also closes the launch)"; }
