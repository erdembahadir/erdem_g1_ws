#!/usr/bin/env bash
# Start the detached container `erdem_g1` (host network, no restart policy, workspace at /ws, runs as the calling user's uid/gid).
# Needs docker: run as   sudo ./docker/run.sh
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; WS="$(cd "$HERE/.." && pwd)"
UIDGID="${SUDO_UID:-$(id -u)}:${SUDO_GID:-$(id -g)}"
if docker ps -a --format '{{.Names}}' | grep -qx erdem_g1; then echo "container erdem_g1 already exists: run ./docker/stop.sh first" >&2; exit 1; fi
CMD=(docker run -d --name erdem_g1 --net=host --restart no --init --cap-drop=ALL --security-opt no-new-privileges
     --user "$UIDGID" -e HOME=/tmp -v "$WS:/ws" -w /ws erdem_g1:jazzy sleep infinity)
echo "+ ${CMD[*]}"
"${CMD[@]}"
docker ps --filter name=erdem_g1 --format 'running: {{.Names}} ({{.Image}}), status {{.Status}}'
