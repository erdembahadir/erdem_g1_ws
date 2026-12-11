#!/usr/bin/env bash
# One screen, read-only:   sudo ./docker/g1_status.sh      (sends only the read-only CheckMode request)
set -uo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/g1_common.sh"
running || { echo "container $C: NOT RUNNING"; exit 0; }
echo "== robot (the /lowcmd rate includes our bridge when it is live)"
in_c timeout 25 python3 "$W/scripts/tools/g1_motion_switcher.py" status 2>&1 | sed 's/^ */  /'
echo "== processes"
for n in bridge zenoh recorder; do p="$(ctl pid "$n")" && echo "  $n: running (pid $p)" || echo "  $n: not running"; done
echo "== bridge"
d="$(in_c timeout 6 ros2 topic echo --once /g1_arm_bridge/diagnostics 2>/dev/null)"
if [ -z "$d" ]; then echo "  no diagnostics"; else
  awk '/key:/{k=$3} /value:/{v=$2; gsub(/\x27/,"",v); if (k ~ /^(state|dry_run|heartbeat_age_s|gravity_comp_scale|remote_data)$/) print "  " k ": " v}' <<<"$d"; fi
echo "== zenoh peers on :7447"
peers="$(in_c ss -Htn state established '( sport = :7447 )' 2>/dev/null | awk '{print $NF}')"
echo "${peers:-none}" | sed 's/^/  /'
for n in bridge zenoh recorder; do echo "== last $n log lines"; last_log "$n" 3 | sed 's/^/  /'; done
