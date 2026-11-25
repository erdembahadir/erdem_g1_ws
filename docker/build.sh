#!/usr/bin/env bash
# Build the arm64 image on the Orin. Needs docker: run as   sudo ./docker/build.sh
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CMD=(docker build -f "$HERE/Dockerfile.orin" -t erdem_g1:jazzy "$HERE")
echo "+ ${CMD[*]}"
"${CMD[@]}"
