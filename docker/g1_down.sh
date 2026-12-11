#!/usr/bin/env bash
# End the session:   sudo ./docker/g1_down.sh
# Bridge: one SIGINT = its normal release (return to the engage pose, ramp, damping, exit); never SIGKILL (the motors keep the last command).
# Then the recorder (writes its summary) and zenoh. The container stays up (sudo ./docker/stop.sh stops it).
set -uo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/g1_common.sh"
running || { echo "g1_down: container $C is not running: nothing to stop"; exit 0; }
stop() {   # <name> <seconds>
  ctl alive "$1" || { echo "  $1: not running"; return 0; }
  ctl signal "$1" INT
  for _ in $(seq 1 $(($2 * 2))); do ctl alive "$1" || { echo "  $1: stopped"; return 0; }; sleep 0.5; done
  return 1
}
# SIGINT makes an engaged bridge MOVE back to its engage pose. After --ready that path drives the hands into the hips: ask first.
if ctl alive bridge; then
  state="$(in_c timeout 6 ros2 topic echo --once /g1_arm_bridge/diagnostics 2>/dev/null | grep -A1 'key: state$' | awk '/value:/{print $2}')"
  case "$state" in
    IDLE|STOPPED|WAIT_STATE) ;;
    *) echo "g1_down: bridge state '${state:-unknown}': stopping it MOVES the arms back to the engage pose (unchecked path; after --ready it hits the hips)."
       echo "         Safe end instead: press L2+B (damping, no motion), then run g1_down.sh again."
       read -r -p "         Return move anyway? [y/N] " a; [ "$a" = y ] || { echo "g1_down: nothing stopped"; exit 1; } ;;
  esac
fi
stop bridge 60 || { echo "g1_down: the bridge is STILL RUNNING after 60 s. NOT killing it. Look at its terminal (Ctrl-C twice there = damping at once). zenoh and recorder left running." >&2; exit 1; }
stop recorder 15 || ctl signal recorder TERM
echo "  recorder summary:"; last_log recorder 14 | sed 's/^/    /'
stop zenoh 5 || { ctl signal zenoh TERM; sleep 1; if ctl alive zenoh; then echo "  zenoh: still running" >&2; exit 1; else echo "  zenoh: stopped (SIGTERM)"; fi; }
