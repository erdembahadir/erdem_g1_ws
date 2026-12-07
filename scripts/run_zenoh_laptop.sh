#!/usr/bin/env bash
# zenoh-bridge-ros2dds 1.10.2 on the laptop (deps/zenoh, no system install), PID-managed like the other components (.run/<component>.pid,
# log .run/<component>.log, stop with scripts/g1_stop_all.sh).
# Usage: scripts/run_zenoh_laptop.sh                real robot: client -> tcp/192.168.1.164:7447 (the Orin), runs inside `g1_shell.sh wifi`
#                                                   (DDS on lo only, domain 0), config/zenoh_laptop.json5
#        scripts/run_zenoh_laptop.sh --test-orin    LOCAL TEST: plays the Orin (router on tcp/127.0.0.1:7447, config/zenoh_orin.json5, domain 0, g1 sim shell)
#        scripts/run_zenoh_laptop.sh --test-laptop  LOCAL TEST: plays the laptop (client -> 127.0.0.1:7447, config/zenoh_laptop.json5, DDS domain 7)
# Multicast scouting and gossip are off in the configs and on the command line: the bridge only ever connects to the endpoint it is given
# (never to the Jackal zenoh router 192.168.1.110:7447).
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$WS/scripts/lib/procmgr.sh"
source "$WS/scripts/lib/zenoh_auth.sh"
SECRETS="${G1_ZENOH_AUTH:-$WS/.secrets/zenoh_auth}"   # "none" is accepted only for the local test roles
BIN="$WS/deps/zenoh/bin1.10.2/zenoh-bridge-ros2dds"
ROLE="${1:-laptop}"
case "$ROLE" in
  laptop|"")     COMP=zenoh;              SH=wifi; CFG=zenoh_laptop.json5; DOMAIN=0; EP=() ;;
  --test-orin)   COMP=zenoh_orin_test;    SH=sim;  CFG=zenoh_orin.json5;   DOMAIN=0; EP=(-l tcp/127.0.0.1:7447) ;;
  --test-laptop) COMP=zenoh_laptop_test;  SH=sim;  CFG=zenoh_laptop.json5; DOMAIN=7; EP=(-e tcp/127.0.0.1:7447) ;;
  *) sed -n 4,9p "$0"; exit 2 ;;
esac
[ -x "$BIN" ] || { echo "run_zenoh_laptop: $BIN missing (see README 'Fresh setup', zenoh download)" >&2; exit 1; }
pm_check_free "$COMP" || exit 1
if [ -z "$G1_WS" ]; then
  G1_CMD="$(printf '%q ' env G1_ZENOH_AUTH="$SECRETS" "$WS/scripts/run_zenoh_laptop.sh" ${1:+"$1"})" exec "$WS/scripts/g1_shell.sh" "$SH"
fi
mkdir -p "$PM_RUN"; LOG="$PM_RUN/$COMP.log"
export RUST_LOG="$ZENOH_LOG_FILTER"   # fixed: a wider filter would print the password
[ "$SECRETS" != none ] || [ "$ROLE" != laptop ] || { echo "run_zenoh_laptop: authentication is mandatory for the robot link" >&2; exit 1; }
case "$CFG" in zenoh_orin*) AROLE=router ;; *) AROLE=client ;; esac
RUNCFG="$PM_RUN/$COMP.json5"; zenoh_auth_config "$WS/config/$CFG" $AROLE "$SECRETS" "$RUNCFG" || exit 1
pm_check_free "$COMP" || exit 1
pm_register_after_exec "$COMP"
exec > >(tee "$LOG") 2>&1
exec "$BIN" -c "$RUNCFG" -d "$DOMAIN" --no-multicast-scouting "${EP[@]}"
