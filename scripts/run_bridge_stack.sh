#!/usr/bin/env bash
# Start MoveIt + the arm/hand bridge against the simulator: `ros2 launch g1_moveit_config sim.launch.py <args>` inside g1_shell.sh sim.
# Usage: scripts/run_bridge_stack.sh [--name COMPONENT] [--domain N] [launch args, e.g. use_rviz:=false sim_hands:=dex3 arm_kp:=30.0]
#   --name    PID-file component name (default stack); needed to run a second stack, e.g. the MoveIt-only side of the zenoh test
#   --domain  ROS_DOMAIN_ID for this stack (default: the g1 shell's 0)
#   split launch args: start_bridge:=false (MoveIt only) / start_moveit:=false (bridge only)
# Simulation only (loopback). A PID file (.run/stack.pid) is written and a second stack is refused; the bridge itself additionally refuses
# to start / shuts down when another /lowcmd or /dex3/*/cmd publisher exists. Stop with scripts/g1_stop_all.sh.
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$WS/scripts/lib/procmgr.sh"
COMP=stack; DOMAIN=""
while true; do case "$1" in --name) COMP="$2"; shift 2;; --domain) DOMAIN="$2"; shift 2;; *) break;; esac; done
pm_check_free "$COMP" || exit 1
if [ -z "$G1_WS" ]; then
  G1_CMD="$(printf '%q ' "$WS/scripts/run_bridge_stack.sh" --name "$COMP" ${DOMAIN:+--domain "$DOMAIN"} "$@")" exec "$WS/scripts/g1_shell.sh" sim
fi
[ -n "$DOMAIN" ] && export ROS_DOMAIN_ID="$DOMAIN"
[ -f "$WS/install/setup.bash" ] || { echo "run_bridge_stack: workspace not built (install/setup.bash missing)" >&2; exit 1; }
cd "$WS" || exit 1
pm_check_free "$COMP" || exit 1
pm_register_after_exec "$COMP"
exec ros2 launch g1_moveit_config sim.launch.py "$@"
