#!/usr/bin/env bash
# Manual tools in the container (started if stopped):
#   sudo ./docker/g1_tool.sh mode silence|status|check|release --robot-supported|restore      (scripts/tools/g1_motion_switcher.py)
#   sudo ./docker/g1_tool.sh remote                                                            (read-only remote button monitor)
set -uo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/g1_common.sh"
case "${1:-}" in mode) T=g1_motion_switcher.py ;; remote) T=g1_remote_monitor.py ;; *) sed -n 2,4p "$0" >&2; exit 2 ;; esac
shift
running || "$HERE/run.sh" || exit 1
in_c_t python3 "$W/scripts/tools/$T" "$@"
