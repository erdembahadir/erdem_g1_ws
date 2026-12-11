#!/usr/bin/env bash
# Runs INSIDE the container: PID files for the processes g1_up.sh starts (logs/run/<name>.pid). Never pkill: a PID is signalled only if its
# command line still matches the name.   g1_ctl.sh run <name> <logfile> cmd... | alive <name> | pid <name> | signal <name> <SIG>
set -uo pipefail
RUN="${G1_WS_DIR:-/ws}/logs/run"
marker() { case "$1" in bridge) echo "g1_arm_bridge/g1_arm_bridge" ;; zenoh) echo "zenoh" ;; recorder) echo "g1_armsdk_record" ;; *) echo "unknown component '$1'" >&2; exit 2 ;; esac; }
pid_of() {   # prints the pid if that process is alive and still ours
  local m p; m="$(marker "$1")"; p="$(cat "$RUN/$1.pid" 2>/dev/null)"
  [[ "$p" =~ ^[0-9]+$ ]] && tr '\0' ' ' 2>/dev/null < "/proc/$p/cmdline" | grep -q -- "$m" && echo "$p"
}
case "${1:-}" in
  run)    name="$2"; log="$3"; shift 3; marker "$name" >/dev/null; mkdir -p "$RUN"; echo $$ > "$RUN/$name.pid"; exec "$@" >> "$log" 2>&1 < /dev/null ;;
  alive)  [ -n "$(pid_of "$2")" ] ;;
  pid)    pid_of "$2" ;;
  signal) p="$(pid_of "$2")"; [ -n "$p" ] && kill -s "$3" "$p" ;;
  *) sed -n 2,3p "$0" >&2; exit 2 ;;
esac
