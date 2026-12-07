#!/usr/bin/env bash
# Start the detached container `erdem_g1` (host network, no restart policy, workspace at /ws, runs as the calling user's uid/gid).
# An existing stopped erdem_g1 is started again; it is created only if absent. Needs docker: run as   sudo ./docker/run.sh
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; WS="$(cd "$HERE/.." && pwd)"
UIDGID="${SUDO_UID:-$(id -u)}:${SUDO_GID:-$(id -g)}"
if docker ps -a --format '{{.Names}}' | grep -qx erdem_g1; then
  if [ "$(docker inspect -f '{{.Image}}' erdem_g1)" != "$(docker inspect -f '{{.Id}}' erdem_g1:jazzy)" ]; then
    echo "WARNING: erdem_g1 was created from an older image: to use the new one run ./docker/stop.sh --rm, then ./docker/run.sh" >&2
  fi
  CMD=(docker start erdem_g1); echo "+ ${CMD[*]}"; "${CMD[@]}"
  docker ps --filter name=erdem_g1 --format 'running: {{.Names}} ({{.Image}}), status {{.Status}}'
  exit 0
fi
CMD=(docker run -d --name erdem_g1 --net=host --restart no --init --cap-drop=ALL --security-opt no-new-privileges
     --user "$UIDGID" -e HOME=/tmp -v "$WS:/ws" -w /ws erdem_g1:jazzy sleep infinity)
echo "+ ${CMD[*]}"
"${CMD[@]}"
docker ps --filter name=erdem_g1 --format 'running: {{.Names}} ({{.Image}}), status {{.Status}}'
