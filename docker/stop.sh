#!/usr/bin/env bash
# Stop and remove the container `erdem_g1` (only that exact name). Run as   sudo ./docker/stop.sh
set -euo pipefail
for CMD in "docker stop erdem_g1" "docker rm erdem_g1"; do echo "+ $CMD"; $CMD; done
