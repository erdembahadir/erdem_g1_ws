# Sourced by g1_up.sh / g1_down.sh / g1_status.sh / g1_tool.sh (they run on the Orin host, under one sudo).
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
C=erdem_g1
W="${G1_C_WS:-/ws}"   # workspace path inside the container
running() { docker ps --format '{{.Names}}' | grep -qx "$C"; }
# command inside the container with the robot environment (G1_SKIP_ENV=1: loopback tests on the laptop)
IN='[ "${G1_SKIP_ENV:-0}" = 1 ] || source "$1/docker/env_robot.sh" >/dev/null; export G1_WS_DIR="$1"; shift; exec "$@"'
in_c()   { docker exec "$C" bash -c "$IN" bash "$W" "$@"; }
in_c_d() { docker exec -d "$C" bash -c "$IN" bash "$W" "$@"; }
in_c_t() { local f=-i; [ -t 0 ] && f=-it; docker exec $f "$C" bash -c "$IN" bash "$W" "$@"; }
ctl()    { in_c "$W/docker/g1_ctl.sh" "$@"; }
last_log() { in_c bash -c 'f=$(ls -t "$0"/logs/*_"$1".log 2>/dev/null | head -1); [ -n "$f" ] && tail -n "$2" "$f" | sed "s/\x1b\[[0-9;]*m//g" | cut -c1-170' "$W" "$1" "${2:-3}"; }   # last_log <name> [lines]
