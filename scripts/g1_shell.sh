#!/usr/bin/env bash
# Start a clean interactive G1 shell. ~/.bashrc is never loaded (no zenoh / Jackal env).
# Usage: g1_shell.sh sim|real|wifi [--py]
set -e
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODE="$1"; PY=0
[ "$2" = "--py" ] && PY=1
case "$MODE" in
  sim)  XML="$WS/config/cyclonedds_lo.xml";   IFACE=lo ;;
  real) XML="$WS/config/cyclonedds_real.xml"; IFACE=enp12s0 ;;
  wifi) XML="$WS/config/cyclonedds_wifi.xml"; IFACE=lo ;;   # real-robot view: DDS on lo only, the Orin is reached through zenoh-bridge-ros2dds (scripts/run_zenoh_laptop.sh); never publish commands from here
  *) echo "usage: $(basename "$0") sim|real|wifi [--py]" >&2; exit 1 ;;
esac
if [ "$PY" = 1 ] && [ ! -x "$WS/.venv_sdk2/bin/python" ]; then
  echo "g1_shell: $WS/.venv_sdk2 not found" >&2; exit 1
fi

RC="$(mktemp /tmp/g1_shell_rc.XXXXXX)"
cat > "$RC" <<RCEOF
rm -f "$RC"
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export CYCLONEDDS_URI="file://$XML"
export G1_WS="$WS"
export G1_MODE="$MODE"
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
if [ "$PY" = 1 ]; then
  export CYCLONEDDS_HOME="$WS/deps/cyclonedds/install"
  export LD_LIBRARY_PATH="\$CYCLONEDDS_HOME/lib\${LD_LIBRARY_PATH:+:\$LD_LIBRARY_PATH}"
  source "$WS/.venv_sdk2/bin/activate"
fi
sdk2run() { "$WS/scripts/sdk2_run.sh" "\$@"; }   # run unitree_sdk2 C++ binaries with their bundled DDS libs
ros2 daemon stop >/dev/null 2>&1 || true
PS1="[g1-$MODE] \u@\h:\w\\\$ "
echo "g1-shell: mode=$MODE RMW=\$RMW_IMPLEMENTATION domain=\$ROS_DOMAIN_ID iface=$IFACE venv=$([ "$PY" = 1 ] && echo yes || echo no)"
[ -n "\$G1_RC" ] && source "\$G1_RC"   # extra definitions for this shell (g1_laptop_up.sh)
[ -n "\$G1_CMD" ] && { eval "\$G1_CMD"; exit \$?; }   # non-interactive use: G1_CMD='...' g1_shell.sh sim
RCEOF

exec env -i HOME="$HOME" USER="${USER:-$(id -un)}" TERM="${TERM:-xterm}" LANG="${LANG:-C.UTF-8}" \
  ${DISPLAY:+DISPLAY="$DISPLAY"} ${WAYLAND_DISPLAY:+WAYLAND_DISPLAY="$WAYLAND_DISPLAY"} \
  ${XAUTHORITY:+XAUTHORITY="$XAUTHORITY"} ${XDG_RUNTIME_DIR:+XDG_RUNTIME_DIR="$XDG_RUNTIME_DIR"} \
  ${G1_CMD:+G1_CMD="$G1_CMD"} ${G1_RC:+G1_RC="$G1_RC"} \
  PATH=/usr/local/bin:/usr/bin:/bin /bin/bash --noprofile --rcfile "$RC" -i
