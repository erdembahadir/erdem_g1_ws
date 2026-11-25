# Shared helpers for PID-file based process management (sourced by run_sim.sh, run_bridge_stack.sh, g1_stop_all.sh, g1_status.sh).
# No pkill/killall and no pattern matching on command lines anywhere: identity = (pid, start time) from /proc, kill authorisation =
# recorded cmdline + exe path must match /proc/<pid> exactly.
PM_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PM_RUN="$PM_WS/.run"
PM_UID="$(id -u)"

pm_strip_stat() { local s; s="$(cat "/proc/$1/stat" 2>/dev/null)" || return 1; printf '%s' "${s##*) }"; }   # fields from "state" on
pm_state()     { local r; r="$(pm_strip_stat "$1")" || return 1; set -- $r; echo "$1"; }
pm_ppid()      { local r; r="$(pm_strip_stat "$1")" || return 1; set -- $r; echo "$2"; }
pm_pgid()      { local r; r="$(pm_strip_stat "$1")" || return 1; set -- $r; echo "$3"; }
pm_starttime() { local r; r="$(pm_strip_stat "$1")" || return 1; set -- $r; echo "${20}"; }
pm_exe()       { readlink "/proc/$1/exe" 2>/dev/null; }
pm_owner()     { stat -c %u "/proc/$1" 2>/dev/null; }
pm_cmd_b64()   { base64 -w0 < "/proc/$1/cmdline" 2>/dev/null; }
pm_cmd_text()  { tr '\0' ' ' < "/proc/$1/cmdline" 2>/dev/null; }
pm_b64_text()  { printf '%s' "$1" | base64 -d 2>/dev/null | tr '\0' ' '; }
pm_alive()     { local st; st="$(pm_state "$1")" || return 1; [ "$st" != "Z" ] && [ "$st" != "X" ]; }   # exists and not zombie

# pm_write <component> <pid> : (re)write .run/<component>.pid with the current /proc data of <pid>
pm_write() {
  mkdir -p "$PM_RUN"
  local f="$PM_RUN/$1.pid"
  { echo "component=$1"; echo "pid=$2"; echo "pgid=$(pm_pgid "$2")"; echo "starttime_ticks=$(pm_starttime "$2")"
    echo "started=$(date -Is)"; echo "uid=$PM_UID"; echo "exe=$(pm_exe "$2")"; echo "cmdline_b64=$(pm_cmd_b64 "$2")"; } > "$f.tmp" && mv "$f.tmp" "$f"
}

# pm_load <file> : sets PM_component PM_pid PM_pgid PM_starttime_ticks PM_started PM_uid PM_exe PM_cmdline_b64
pm_load() {
  local line k v; unset PM_component PM_pid PM_pgid PM_starttime_ticks PM_started PM_uid PM_exe PM_cmdline_b64
  while IFS= read -r line; do k="${line%%=*}"; v="${line#*=}"   # not "IFS== read": that strips the trailing = of base64
    case "$k" in component|pid|pgid|starttime_ticks|started|uid|exe|cmdline_b64) printf -v "PM_$k" '%s' "$v";; esac; done < "$1"
  [ -n "$PM_pid" ]
}

# same process as recorded (pid not reused, not a zombie)
pm_same_process() { pm_alive "$PM_pid" && [ "$(pm_starttime "$PM_pid")" = "$PM_starttime_ticks" ]; }
# the cmdline/exe still match what was recorded (required before anything is signalled)
pm_identity_ok() { [ "$(pm_owner "$PM_pid")" = "$PM_UID" ] && [ "$(pm_cmd_b64 "$PM_pid")" = "$PM_cmdline_b64" ] && [ "$(pm_exe "$PM_pid")" = "$PM_exe" ]; }

# pm_check_free <component> : exit 1 (message) if a live PID file exists, remove a stale one
pm_check_free() {
  local f="$PM_RUN/$1.pid"; [ -f "$f" ] || return 0
  if pm_load "$f" && pm_same_process; then
    echo "ERROR: '$1' is already running (pid $PM_pid, pgid $PM_pgid, since $PM_started). Stop it with scripts/g1_stop_all.sh first." >&2; return 1
  fi
  echo "note: removing stale PID file for '$1'" >&2; rm -f "$f"; return 0
}

# pm_register_after_exec <component> : call right before 'exec' of the real program ($$ keeps its pid). Writes the PID file now and
# refreshes it in the background once the exec has happened (exe no longer the shell), so the recorded cmdline is the final one.
pm_register_after_exec() {
  local comp="$1" pid=$$ shell_exe; shell_exe="$(pm_exe $$)"
  pm_write "$comp" "$pid"
  ( for _ in $(seq 1 100); do
      sleep 0.2; pm_alive "$pid" || exit 0
      if [ "$(pm_exe "$pid")" != "$shell_exe" ]; then sleep 0.5; pm_alive "$pid" && pm_write "$comp" "$pid"; exit 0; fi
    done ) </dev/null >/dev/null 2>&1 &
  disown 2>/dev/null || true
}

pm_group_members() { local d p r; for d in /proc/[0-9]*; do p="${d#/proc/}"; r="$(pm_strip_stat "$p")" || continue; set -- $r; [ "$3" = "$PM_QUERY_PGID" ] && [ "$1" != "Z" ] && echo "$p"; done; return 0; }
# group may be signalled only if it is not our own group and every live member is owned by us
pm_group_safe() {
  local pg="$1" m
  [ "$pg" -gt 1 ] 2>/dev/null || return 1
  [ "$pg" != "$(pm_pgid $$)" ] || return 1
  PM_QUERY_PGID="$pg"; local members; members="$(pm_group_members)"; [ -n "$members" ] || return 1
  for m in $members; do [ "$(pm_owner "$m")" = "$PM_UID" ] || return 1; done
  return 0
}

# orphan candidates: our own processes whose exe is exactly one of the components, not tracked by any PID file
PM_ORPHAN_EXES=(
  "$(readlink -f "$PM_WS/deps/unitree_mujoco/simulate/build/unitree_mujoco" 2>/dev/null)"
  "$(readlink -f "$PM_WS/install/g1_arm_bridge/lib/g1_arm_bridge/g1_arm_bridge" 2>/dev/null)"
  "/opt/ros/jazzy/lib/moveit_ros_move_group/move_group"
  "$(readlink -f "$PM_WS/deps/zenoh/bin1.10.2/zenoh-bridge-ros2dds" 2>/dev/null)"
)
pm_tracked_pids_and_pgids() {   # prints "pid <n>" / "pgid <n>" for every live PID file
  local f; for f in "$PM_RUN"/*.pid; do [ -f "$f" ] || continue; pm_load "$f" && pm_same_process && { echo "pid $PM_pid"; echo "pgid $PM_pgid"; }; done
}
pm_find_orphans() {
  local tracked; tracked="$(pm_tracked_pids_and_pgids)"
  local d p exe e hit anc depth
  for d in /proc/[0-9]*; do p="${d#/proc/}"; [ "$(pm_owner "$p")" = "$PM_UID" ] || continue; pm_alive "$p" || continue
    exe="$(pm_exe "$p")"; hit=0; for e in "${PM_ORPHAN_EXES[@]}"; do [ -n "$e" ] && [ "$exe" = "$e" ] && hit=1; done; [ $hit = 1 ] || continue
    if printf '%s\n' "$tracked" | grep -qx "pgid $(pm_pgid "$p")"; then continue; fi
    anc="$p"; depth=0; hit=0
    while [ -n "$anc" ] && [ "$anc" -gt 1 ] && [ $depth -lt 30 ]; do printf '%s\n' "$tracked" | grep -qx "pid $anc" && hit=1 && break; anc="$(pm_ppid "$anc")"; depth=$((depth+1)); done
    [ $hit = 1 ] || echo "$p"
  done
}
