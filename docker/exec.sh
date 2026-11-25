#!/usr/bin/env bash
# Interactive shell inside the running container with the robot environment (docker/env_robot.sh). Run as   sudo ./docker/exec.sh
# Extra arguments run a single command instead:   sudo ./docker/exec.sh ros2 topic list
set -euo pipefail
if [ $# -eq 0 ]; then CMD=(docker exec -it erdem_g1 bash --rcfile /ws/docker/env_robot.sh -i)
else CMD=(docker exec -it erdem_g1 bash -c 'source /ws/docker/env_robot.sh >/dev/null; exec "$@"' bash "$@"); fi
echo "+ ${CMD[*]}"
"${CMD[@]}"
