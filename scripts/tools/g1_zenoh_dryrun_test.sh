#!/usr/bin/env bash
# Loopback rehearsal of Part B (lowcmd DRY RUN over authenticated zenoh). Nothing real is touched. Usage, from a normal terminal:
#   scripts/tools/g1_zenoh_dryrun_test.sh [log dir]
# "Orin" = domain 0: simulator (holding, -a 1), a dummy onboard /lowcmd writer, recorder, bridge in dry mode, zenoh router.
# "Laptop" = domain 7: zenoh client, real.launch.py (move_group + heartbeat), g1_dryrun_goals.py. Ends with the peak memory of each process.
# Holds a systemd sleep inhibitor: a suspend (lid closed) during an earlier run left it to be killed after resume (exit 137).
set -uo pipefail
SELF="$(readlink -f "${BASH_SOURCE[0]}")"; WS="$(cd "$(dirname "$SELF")/../.." && pwd)"; cd "$WS"
if [ -z "${G1_INHIBITED:-}" ]; then
  G1_INHIBITED=1 exec systemd-inhibit --what=sleep:handle-lid-switch --who=g1-test --why="zenoh dry-run rehearsal" "$SELF" "$@"
fi
if [ -z "${G1_WS:-}" ]; then G1_CMD="$(printf '%q ' "$SELF" "$@")" exec "$WS/scripts/g1_shell.sh" sim; fi
L="${1:-$(mktemp -d /tmp/g1_zdry_XXXXXX)}"; mkdir -p "$L"; echo "logs: $L"
scripts/g1_stop_all.sh >/dev/null
PIDS=()
bg() { local log="$1"; shift; setsid env --default-signal=INT,QUIT "$@" > "$L/$log" 2>&1 < /dev/null & PIDS+=($!); }   # own process group each
cleanup() {
  for p in "${PIDS[@]}"; do kill -INT -- "-$p" 2>/dev/null; done; sleep 4
  for p in "${PIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
  scripts/g1_stop_all.sh --include-orphans | tail -3
}
trap cleanup EXIT

bg mem.log python3 -c '
import os, time
while True:
    for d in os.listdir("/proc"):
        try:
            if not d.isdigit() or os.stat("/proc/"+d).st_uid != os.getuid(): continue
            a = open("/proc/"+d+"/cmdline","rb").read().split(b"\0")
            rss = int(open("/proc/"+d+"/statm").read().split()[1]) * os.sysconf("SC_PAGE_SIZE") // 1048576
        except OSError: continue
        names = [os.path.basename(x).decode(errors="replace") for x in a[:3]]
        for n in names:
            if n.startswith(("g1_", "zenoh-bridge", "unitree_mujoco", "move_group", "robot_state_pub", "static_transform")): print(d, n, rss, flush=True); break
    time.sleep(1)
'
bg sim.log scripts/run_sim.sh -a 1; sleep 5
bg onboard.log python3 -c '
import rclpy; from unitree_hg.msg import LowCmd
rclpy.init(); n = rclpy.create_node("dummy_onboard"); p = n.create_publisher(LowCmd, "/lowcmd", 1); n.create_timer(0.002, lambda: p.publish(LowCmd())); rclpy.spin(n)'
bg record.log python3 scripts/tools/g1_armsdk_record.py --topic /lowcmd_dryrun; REC=${PIDS[-1]}
bg bridge.log env G1_WS_DIR="$WS" G1_SKIP_ENV=1 docker/run_bridge_lowcmd.sh dry -p hand_state_topic_left:=/lf/dex3/left/state -p hand_state_topic_right:=/lf/dex3/right/state
bg zenoh_orin.log scripts/run_zenoh_laptop.sh --test-orin; sleep 3
bg zenoh_laptop.log scripts/run_zenoh_laptop.sh --test-laptop; sleep 3
bg moveit.log env ROS_DOMAIN_ID=7 ros2 launch g1_moveit_config real.launch.py zenoh:=false use_rviz:=False
ROS_DOMAIN_ID=7 timeout -s INT 120 python3 scripts/tools/g1_dryrun_goals.py 2>&1 | grep -v multicast | tee "$L/goals.log"
RC=${PIPESTATUS[0]}
echo "== topics on the laptop domain"
ROS_DOMAIN_ID=7 timeout 20 ros2 topic list --no-daemon --spin-time 3 | grep -E 'lowcmd|lowstate|arm_sdk|dex3|api|joint_states|g1_arm_bridge'
kill -INT -- "-$REC"; for _ in $(seq 600); do kill -0 "$REC" 2>/dev/null || break; sleep 0.2; done   # the summary takes a while
echo "== recorder (Orin side)"; sed -n '/===== summary/,$p' "$L/record.log"
echo "== peak resident memory [MiB] per process"
awk '{k=$2" (pid "$1")"; if ($3>m[k]) m[k]=$3} END {for (k in m) printf "%7d  %s\n", m[k], k}' "$L/mem.log" | sort -rn
free -m | head -2
grep -q 'RESULT: ALL PASS' "$L/goals.log" && [ "$RC" = 0 ]
