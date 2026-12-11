#!/usr/bin/env bash
# One command to start a session on the Orin:   sudo ./docker/g1_up.sh dry|live
# Starts the container if stopped (builds nothing), starts zenoh and the recorder DETACHED in it (logs/<date>_*.log), for live checks that
# /lowcmd is silent, then runs the bridge in THIS terminal (live asks you to type 'live'). Refuses if anything of it is already running.
# End the session with   sudo ./docker/g1_down.sh   (also after the bridge was stopped by hand or by the remote e-stop).
set -uo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/g1_common.sh"
case "${1:-}" in dry) TOPIC=/lowcmd_dryrun ;; live) TOPIC=/lowcmd ;; *) echo "usage: sudo ./docker/g1_up.sh dry|live" >&2; exit 2 ;; esac
MODE="$1"
"$HERE/run.sh" || exit 1
for n in bridge zenoh recorder; do
  ! ctl alive "$n" || { echo "g1_up: '$n' is already running: refusing. Stop the session first: sudo ./docker/g1_down.sh" >&2; exit 1; }
done
if [ "$MODE" = live ]; then
  out="$(in_c python3 "$W/scripts/tools/g1_motion_switcher.py" silence 2>&1)"; echo "$out"
  grep -qE ' 0 messages/s' <<<"$out" || { echo "g1_up: /lowcmd is NOT silent (or could not be measured): the robot is not in debug mode. Nothing started." >&2; exit 1; }
fi
STAMP="$(date +%Y%m%d_%H%M%S)"
in_c mkdir -p "$W/logs/run" || exit 1
ZENOH="${G1_ZENOH_CMD:-$W/docker/run_zenoh_orin.sh}"
in_c_d "$W/docker/g1_ctl.sh" run zenoh "$W/logs/${STAMP}_zenoh.log" $ZENOH
in_c_d "$W/docker/g1_ctl.sh" run recorder "$W/logs/${STAMP}_recorder.log" python3 -u "$W/scripts/tools/g1_armsdk_record.py" --topic "$TOPIC" --csv "$W/logs/${STAMP}_record.csv"
sleep 3
for n in zenoh recorder; do
  ctl alive "$n" || { echo "g1_up: $n did not start:" >&2; last_log "$n" 5 >&2; "$HERE/g1_down.sh"; exit 1; }
done
echo "g1_up: zenoh and recorder running (logs/${STAMP}_*.log). Bridge ($MODE) in this terminal. Do not close it; Ctrl-C once = release, twice = damp now."
in_c_t env G1_LOG="$W/logs/${STAMP}_bridge.log" G1_PIDFILE="$W/logs/run/bridge.pid" "$W/docker/run_bridge_lowcmd.sh" "$MODE" ${G1_BRIDGE_ARGS:-}
rc=$?
echo "g1_up: the bridge has exited (code $rc). zenoh and the recorder are still running: sudo ./docker/g1_down.sh"
exit $rc
