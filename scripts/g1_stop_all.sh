#!/usr/bin/env bash
# Stop the components started by run_sim.sh / run_bridge_stack.sh, using the PID files in .run/ only.
# For each PID file: the pid must be alive, owned by me, the same process as recorded (start time), and /proc/<pid>/cmdline and exe must match
# the recorded ones. Then SIGINT to the process group (or the pid alone if the group is not exclusively mine), wait 5 s, SIGTERM, wait 3 s,
# SIGKILL as last resort, remove the PID file. No pkill/killall, no pattern matching on command lines.
# Usage: scripts/g1_stop_all.sh [--dry-run] [--include-orphans]
#   --include-orphans  also stop orphan candidates (my unitree_mujoco / g1_arm_bridge / move_group without a PID file), only after an exact
#                      /proc/<pid>/exe path match, the pid alone (not its group)
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/lib/procmgr.sh"
DRY=0; ORPH=0
for a in "$@"; do case "$a" in --dry-run) DRY=1;; --include-orphans) ORPH=1;; -h|--help) sed -n 2,9p "$0"; exit 0;; *) echo "unknown option $a" >&2; exit 2;; esac; done
say() { if [ $DRY = 1 ]; then echo "[dry-run] $*"; else echo "$*"; fi; }

# signal sequence on a target: "pid <n>" or "group <pgid>"
stop_target() {   # $1 kind (pid|group) $2 id $3 label
  local kind="$1" id="$2" label="$3" sig
  local -a steps=("INT 5" "TERM 3" "KILL 2")
  local step t
  for step in "${steps[@]}"; do
    set -- $step; sig="$1"; t="$2"
    say "  SIG$sig -> $label ($kind $id), waiting up to ${t}s"
    [ $DRY = 1 ] && return 0
    if [ "$kind" = group ]; then kill -"$sig" -- "-$id" 2>/dev/null; else kill -"$sig" "$id" 2>/dev/null; fi
    local i; for i in $(seq 1 $((t*5))); do
      sleep 0.2
      if [ "$kind" = group ]; then PM_QUERY_PGID="$id"; [ -z "$(pm_group_members)" ] && return 0
      else pm_alive "$id" || return 0; fi
    done
  done
  return 1
}

rc=0; shopt -s nullglob
files=("$PM_RUN"/*.pid)
[ ${#files[@]} -eq 0 ] && echo "no PID files in $PM_RUN"
for f in "${files[@]}"; do
  pm_load "$f" || { echo "bad PID file $f (left in place)"; rc=1; continue; }
  comp="$PM_component"
  if ! pm_alive "$PM_pid"; then say "$comp: pid $PM_pid is not running -> removing stale PID file"; [ $DRY = 1 ] || rm -f "$f"; continue; fi
  if [ "$(pm_starttime "$PM_pid")" != "$PM_starttime_ticks" ]; then say "$comp: pid $PM_pid was reused by another process -> removing stale PID file, not touching the process"; [ $DRY = 1 ] || rm -f "$f"; continue; fi
  if ! pm_identity_ok; then
    echo "$comp: pid $PM_pid is alive but does NOT match the record (owner/cmdline/exe) -> NOT touching it, PID file kept"
    echo "    recorded: $(pm_b64_text "$PM_cmdline_b64")"; echo "    current : $(pm_cmd_text "$PM_pid")"; rc=1; continue
  fi
  if pm_group_safe "$PM_pgid" && [ "$(pm_pgid "$PM_pid")" = "$PM_pgid" ]; then kind=group; id="$PM_pgid"; else kind=pid; id="$PM_pid"; fi
  say "$comp: pid $PM_pid pgid $PM_pgid since $PM_started: $(pm_b64_text "$PM_cmdline_b64")"
  [ $kind = pid ] && say "  (process group not exclusively mine or not the recorded one: signalling the pid only)"
  if stop_target "$kind" "$id" "$comp"; then [ $DRY = 1 ] || { rm -f "$f"; echo "  $comp stopped, PID file removed"; }
  else echo "  $comp: could not be stopped"; rc=1; fi
done

# orphan candidates
orph="$(pm_find_orphans)"
if [ -n "$orph" ]; then
  echo "orphan candidates (my processes without a PID file):"
  for p in $orph; do echo "  pid $p exe $(pm_exe "$p") started $(ps -o lstart= -p "$p" 2>/dev/null | sed 's/  */ /g') cmd: $(pm_cmd_text "$p" | cut -c1-120)"; done
  if [ $ORPH = 1 ]; then
    for p in $orph; do
      exe="$(pm_exe "$p")"; ok=0; for e in "${PM_ORPHAN_EXES[@]}"; do [ -n "$e" ] && [ "$exe" = "$e" ] && ok=1; done
      if [ $ok = 1 ] && [ "$(pm_owner "$p")" = "$PM_UID" ]; then stop_target pid "$p" "orphan $(basename "$exe")" || { echo "  could not stop orphan $p"; rc=1; }
      else echo "  orphan $p: exe no longer matches exactly, skipped"; fi
    done
  else echo "  (not touched; use --include-orphans to stop them)"; fi
else echo "no orphan candidates"; fi
exit $rc
