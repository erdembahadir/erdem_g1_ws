#!/usr/bin/env bash
# Show what is running: components from the PID files in .run/ + orphan candidates, and (inside g1_shell.sh sim|real) the publisher count
# and node names on the command topics. Run outside a g1 shell it re-launches itself inside `g1_shell.sh sim`.
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$WS/scripts/lib/procmgr.sh"
if [ "$1" != "--topics-only" ]; then
echo "== components (PID files in $PM_RUN)"
shopt -s nullglob; n=0
for f in "$PM_RUN"/*.pid; do
  n=$((n+1)); pm_load "$f" || { echo "  bad PID file $f"; continue; }
  if ! pm_alive "$PM_pid"; then echo "  $PM_component: NOT RUNNING (stale PID file, pid $PM_pid)"
  elif [ "$(pm_starttime "$PM_pid")" != "$PM_starttime_ticks" ]; then echo "  $PM_component: stale (pid $PM_pid was reused)"
  elif ! pm_identity_ok; then echo "  $PM_component: pid $PM_pid ALIVE but cmdline/exe differ from the record (still starting?)"
  else echo "  $PM_component: running, pid $PM_pid pgid $PM_pgid since $PM_started  [$(pm_b64_text "$PM_cmdline_b64" | cut -c1-100)]"
    case "$PM_component" in zenoh*)   # zenoh bridge: sockets of that pid (listen / established) and the last log lines
      ss -Htnpa 2>/dev/null | grep "pid=$PM_pid," | awk '{printf "      %-10s %s -> %s\n", $1, $4, $5}'
      if ss -Htnpa 2>/dev/null | grep "pid=$PM_pid," | grep -q "192.168.1.110"; then echo "      !!! CONNECTED TO THE JACKAL ZENOH ROUTER 192.168.1.110: stop this bridge (scripts/g1_stop_all.sh)"; fi
      [ -f "$PM_RUN/$PM_component.log" ] && tail -n 2 "$PM_RUN/$PM_component.log" | sed 's/\x1b\[[0-9;]*m//g' | cut -c1-150 | sed 's/^/      log: /' ;;
    esac
  fi
done
[ $n -eq 0 ] && echo "  (none)"
echo "== orphan candidates (my unitree_mujoco / g1_arm_bridge / move_group without a PID file)"
orph="$(pm_find_orphans)"
if [ -z "$orph" ]; then echo "  (none)"; else for p in $orph; do echo "  pid $p $(pm_exe "$p") : $(pm_cmd_text "$p" | cut -c1-100)"; done; fi
fi
if [ -z "$G1_WS" ]; then
  G1_CMD="$(printf '%q ' "$WS/scripts/g1_status.sh" --topics-only)" exec "$WS/scripts/g1_shell.sh" sim
fi
[ "$1" = "--topics-only" ] && shift
echo "== command topics"
echo "  (g1 shell: mode ${G1_MODE:-?}, domain $ROS_DOMAIN_ID, RMW $RMW_IMPLEMENTATION)"
for t in /lowcmd /arm_sdk /dex3/left/cmd /dex3/right/cmd; do
  out="$(ros2 topic info -v "$t" --no-daemon --spin-time 2 2>&1)"
  cnt="$(printf '%s\n' "$out" | awk '/^Publisher count:/{print $3; exit}')"; cnt="${cnt:-0}"
  names="$(printf '%s\n' "$out" | awk '/^Publisher count:/{p=1;next} /^Subscription count:/{p=0} p&&/^Node name:/{printf "%s%s", sep, $3; sep=", "}')"
  printf '  %-18s publishers: %s%s\n' "$t" "$cnt" "${names:+  (nodes: $names)}"
done
