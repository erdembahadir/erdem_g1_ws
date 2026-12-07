#!/usr/bin/env bash
# Stop the container `erdem_g1` (only that exact name); it is kept and docker/run.sh starts it again. Run as   sudo ./docker/stop.sh
# --rm  also remove it (needed after an image rebuild, so that run.sh creates it from the new image).
set -euo pipefail
case "${1:-}" in ""|--rm) ;; *) echo "usage: $0 [--rm]" >&2; exit 2 ;; esac
CMD=(docker stop erdem_g1); echo "+ ${CMD[*]}"; "${CMD[@]}"
if [ "${1:-}" = --rm ]; then CMD=(docker rm erdem_g1); echo "+ ${CMD[*]}"; "${CMD[@]}"; fi
