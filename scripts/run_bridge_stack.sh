#!/usr/bin/env bash
# Start MoveIt + the arm/hand bridge against the simulator: `ros2 launch g1_moveit_config sim.launch.py <args>` inside g1_shell.sh sim.
# Usage: scripts/run_bridge_stack.sh [launch args, e.g. use_rviz:=false sim_hands:=dex3 arm_kp:=30.0]
# Simulation only (loopback). A PID file (.run/stack.pid) is written and a second stack is refused; the bridge itself additionally refuses
# to start / shuts down when another /lowcmd or /dex3/*/cmd publisher exists. Stop with scripts/g1_stop_all.sh.
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$WS/scripts/lib/procmgr.sh"
pm_check_free stack || exit 1
if [ -z "$G1_WS" ]; then
  G1_CMD="$(printf '%q ' "$WS/scripts/run_bridge_stack.sh" "$@")" exec "$WS/scripts/g1_shell.sh" sim
fi
[ -f "$WS/install/setup.bash" ] || { echo "run_bridge_stack: workspace not built (install/setup.bash missing)" >&2; exit 1; }
cd "$WS" || exit 1
pm_check_free stack || exit 1
pm_register_after_exec stack
exec ros2 launch g1_moveit_config sim.launch.py "$@"
