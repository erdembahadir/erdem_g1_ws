#!/usr/bin/env bash
# One command on the laptop:   scripts/g1_laptop_up.sh
# Starts real.launch.py (RViz, move_group, heartbeat, authenticated zenoh) in the background with its log in logs/, then leaves ONE control shell
# with g1_engage, g1_release, g1_diag, g1_pose, g1_joint, g1_gscale, g1_mode. Leaving the control shell stops the launch (the heartbeat stops:
# an engaged bridge then HOLDS, LINK_LOST). Ctrl-C in the control shell does not reach the launch.
# --loopback : LOCAL TEST against a bridge on this machine behind "run_zenoh_laptop.sh --test-orin" (DDS domain 7, no RViz).
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$WS/scripts/lib/procmgr.sh"
LOOP=0; [ "${1:-}" = "--loopback" ] && LOOP=1
pm_check_free laptop_launch || exit 1
# (--loopback works on its own DDS domain and may run next to the simulator)
[ $LOOP = 1 ] || pm_check_free sim || { echo "g1_laptop_up: the simulator uses the same DDS domain: its tools would reach the real bridge. Stop it first." >&2; exit 1; }
mkdir -p "$WS/logs" "$PM_RUN"; LOG="$WS/logs/$(date +%Y%m%d_%H%M%S)_laptop_launch.log"
if [ $LOOP = 1 ]; then
  SH=sim; PRE='export ROS_DOMAIN_ID=7; "$G1_WS/scripts/run_zenoh_laptop.sh" --test-laptop & '; ARGS="zenoh:=false use_rviz:=False"
else
  SH=wifi; PRE=''; ARGS=""
fi
G1_CMD="${PRE}exec ros2 launch g1_moveit_config real.launch.py $ARGS" setsid env --default-signal=INT,QUIT \
  systemd-inhibit --what=sleep:handle-lid-switch --who=g1 --why="operator heartbeat" "$WS/scripts/g1_shell.sh" $SH > "$LOG" 2>&1 < /dev/null &
LPID=$!
sleep 0.5; pm_write laptop_launch "$LPID"
stop_launch() {
  trap - EXIT HUP TERM
  local p
  members() { ps -eo pid=,pgid=,stat= | awk -v g="$LPID" '$2 == g && $3 !~ /^Z/ {print $1}'; }
  for p in $(members); do case "$(pm_cmd_text "$p")" in *python*"ros2 launch g1_moveit_config real.launch.py"*) kill -INT "$p" 2>/dev/null ;; esac; done
  for _ in $(seq 1 60); do pm_alive "$LPID" || break; sleep 0.5; done
  [ -z "$(members)" ] || { echo "g1_laptop_up: stopping the rest of the launch group"; kill -TERM -- "-$LPID" 2>/dev/null; }
  rm -f "$PM_RUN/laptop_launch.pid"; echo "g1_laptop_up: launch stopped (log $LOG)"
}
trap stop_launch EXIT; trap 'exit 1' HUP TERM; trap '' INT
echo "g1_laptop_up: starting the launch, log $LOG"
for _ in $(seq 1 120); do
  grep -q "You can start planning now" "$LOG" && break
  pm_alive "$LPID" || { echo "g1_laptop_up: the launch exited:" >&2; tail -n 15 "$LOG" >&2; exit 1; }
  sleep 0.5
done
grep -q "You can start planning now" "$LOG" || echo "g1_laptop_up: move_group not ready after 60 s: check $LOG"
RC="$WS/scripts/laptop_aliases.sh"
if [ $LOOP = 1 ]; then
  RC="$WS/logs/laptop_loopback.rc"; printf 'export ROS_DOMAIN_ID=7\nsource "%s"\n' "$WS/scripts/laptop_aliases.sh" > "$RC"
  [ -z "${G1_CONTROL_CMD:-}" ] || export G1_CMD="$G1_CONTROL_CMD"   # test hook: run this in the control shell instead of a prompt
fi
( trap - INT; G1_RC="$RC" "$WS/scripts/g1_shell.sh" $SH )
