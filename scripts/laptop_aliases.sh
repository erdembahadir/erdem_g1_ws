# Sourced by the control shell of scripts/g1_laptop_up.sh (inside g1_shell). Functions, so they also work in scripted shells.
# One service call, ONE result line. Never pipe `ros2 service call` into tail / grep: its reply ends with a blank line and the pipe hides the status.
# Exit status: 0 success, 1 refused by the bridge, 3 no service (nothing sent), 124 sent but no reply within 15 s, 2 anything else.
_g1_call() {   # <label> <service> <type> [request]
  local label="$1" svc="$2" out rc=0; shift
  out="$(PYTHONUNBUFFERED=1 timeout -k 2 15 ros2 service call "$@" 2>&1)" || rc=$?
  local re='(success|successful)=(True|False), (message|reason)=([^'$'\n'']*)'
  if [[ "$out" =~ $re ]]; then
    local key="${BASH_REMATCH[1]}" val="${BASH_REMATCH[2]}" msg="${BASH_REMATCH[4]}"
    if [ "$key" = success ]; then msg="${msg%)}"; else msg="${msg%)])}"; fi   # end of the reply's repr
    msg="${msg:1:${#msg}-2}"                                   # its quotes
    if [ "$val" = True ]; then echo "$label: $key=True${msg:+  $msg}"; return 0; fi
    echo "$label: $key=False${msg:+  $msg}" >&2; return 1
  fi
  if [ $rc = 124 ] || [ $rc = 137 ]; then
    if [[ "$out" == *"making request"* ]]; then
      echo "$label: TIMEOUT: request sent, no reply within 15 s. It may still take effect: check g1_diag." >&2; return 124
    fi
    echo "$label: NO SERVICE $svc within 15 s (bridge not running, or the link is down). Nothing was sent." >&2; return 3
  fi
  out="$(grep -v '^[[:space:]]*$' <<< "$out" | tail -n 1)"
  echo "$label: ERROR: ros2 service call failed (exit $rc): $out" >&2; return 2
}
_g1_trigger() { _g1_call "$1" "/g1_arm_bridge/$1" std_srvs/srv/Trigger; }
g1_engage()  { _g1_trigger engage; }
g1_release() {   # MOVES: back to the engage pose
  echo "release MOVES the arms back to the engage pose (unchecked path; after --ready it hits the hips). Safe end instead: L2+B."
  local a; read -r -p "Return move anyway? [y/N] " a; [ "$a" = y ] || { echo "nothing sent"; return 1; }; _g1_trigger release
}
g1_diag() {
  local out rc=0
  out="$(timeout 8 ros2 topic echo --once /g1_arm_bridge/diagnostics 2>/dev/null)" || rc=$?
  if [ $rc != 0 ] || [[ "$out" != *key:* ]]; then echo "diag: NO DATA from /g1_arm_bridge/diagnostics (bridge not running, or the link is down)" >&2; return 1; fi
  awk '/key:/{k=$3} /value:/{v=$2; gsub(/\x27/,"",v); if (k ~ /^(state|dry_run|active_controllers|heartbeat_age_s|gravity_comp_scale|remote_data|max_error_rad)$/) print "  " k ": " v}' <<< "$out"
}
g1_pose()  { python3 "$G1_WS/scripts/tools/g1_pose_goal.py" "$@"; }
g1_hand() {   # g1_hand left|right open|close|grasp|pinch|point   |   g1_hand left|right --joint index_0 --deg -30   |   g1_hand left|right --set "index_0=-0.5,thumb_2=0.8" (rad)
  [[ "${1:-}" =~ ^(left|right)$ ]] && [ $# -ge 2 ] || { echo "usage: g1_hand left|right open|close|grasp|pinch|point | --joint <j> --deg <d> | --set \"j=rad,...\"" >&2; return 2; }
  python3 "$G1_WS/scripts/tools/g1_hand.py" "$@"
}
g1_hand_open()  { [[ "${1:-}" =~ ^(left|right)$ ]] || { echo "usage: g1_hand_open left|right" >&2; return 2; }; python3 "$G1_WS/scripts/tools/g1_hand.py" open "$1"; }    # shows the finger targets, asks y/N
g1_hand_close() { [[ "${1:-}" =~ ^(left|right)$ ]] || { echo "usage: g1_hand_close left|right" >&2; return 2; }; python3 "$G1_WS/scripts/tools/g1_hand.py" close "$1"; }   # needs the bridge started with hands_enabled:=true
g1_joint() { python3 "$G1_WS/scripts/tools/g1_single_joint_move.py" "$@"; }
g1_gscale() {   # g1_gscale 0.5   (0.0..1.0; the bridge ramps it and refuses during a trajectory)
  [[ "${1:-}" =~ ^(0(\.[0-9]+)?|1(\.0+)?)$ ]] || { echo "usage: g1_gscale <0.0..1.0>" >&2; return 2; }
  local v="$1"; [[ "$v" == *.* ]] || v="$v.0"
  _g1_call "gscale $v" /g1_arm_bridge/set_parameters rcl_interfaces/srv/SetParameters "{parameters: [{name: gravity_comp_scale, value: {type: 3, double_value: $v}}]}"
}
g1_mode() {   # runs on the Orin over the SSH master socket (asks the sudo password): g1_mode silence|status|check|release --robot-supported|restore
  case "${1:-}" in silence|status|check|restore) [ $# -eq 1 ] ;; release) [ "${2:-}" = --robot-supported ] && [ $# -eq 2 ] ;; *) false ;; esac ||
    { echo "usage: g1_mode silence|status|check|release --robot-supported|restore" >&2; return 2; }
  ssh -t -S "$HOME/.ssh/g1-orin.sock" unitree@192.168.1.164 "cd ~/erdem_g1_ws && sudo ./docker/g1_tool.sh mode $*"
}
g1_help() { echo "g1_engage  g1_release  g1_diag  g1_pose --arm left|right ...  g1_joint --joint <j> --deg <d> [--stay]  g1_gscale <x>  g1_hand left|right open|close|grasp|pinch|point|--joint..|--set..  (g1_hand_open|g1_hand_close left|right)  g1_mode <cmd>   (exit: also closes the launch)"; }
