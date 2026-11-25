#!/usr/bin/env bash
# Start the unitree_mujoco C++ simulator (config: deps/unitree_mujoco/simulate/config.yaml) in the clean sim env.
# Usage: scripts/run_sim.sh [--hands dex3|rubber] [extra unitree_mujoco args, e.g. -r g1]
#   --hands dex3   (default) scene_29dof_dex3.xml + Dex3 hands over rt/dex3/* (config.yaml: enable_dex3 1)
#   --hands rubber the original scene_29dof.xml (rubber hands, no hand DDS): -s scene_29dof.xml -d 0
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
HANDS=dex3
if [ "$1" = "--hands" ]; then HANDS="$2"; shift 2; fi
case "$HANDS" in
  dex3) EXTRA=() ;;
  rubber) EXTRA=(-s scene_29dof.xml -d 0) ;;
  *) echo "run_sim: --hands must be dex3 or rubber" >&2; exit 1 ;;
esac
if [ -z "$G1_WS" ]; then   # not inside g1_shell.sh: re-launch ourselves in a clean sim shell
  G1_CMD="$(printf '%q ' "$WS/scripts/run_sim.sh" --hands "$HANDS" "$@")" exec "$WS/scripts/g1_shell.sh" sim
fi
BIN="$WS/deps/unitree_mujoco/simulate/build/unitree_mujoco"
[ -x "$BIN" ] || { echo "run_sim: $BIN not built" >&2; exit 1; }
cd "$WS/deps/unitree_mujoco/simulate/build" || exit 1
exec "$WS/scripts/sdk2_run.sh" ./unitree_mujoco "${EXTRA[@]}" "$@"
