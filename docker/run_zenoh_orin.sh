#!/usr/bin/env bash
# Run INSIDE the container (docker/exec.sh): zenoh-bridge-ros2dds 1.10.2 for the laptop link. Foreground, stop with Ctrl-C.
# DDS side: CYCLONEDDS_URI = config/cyclonedds_orin.xml (eth0 only), domain 0. Zenoh side: router on tcp/192.168.1.164:7447 (Wi-Fi address only),
# no scouting, no outgoing connections, strict allow-list (config/zenoh_orin.json5). Never connects to the Jackal router 192.168.1.110:7447.
set -uo pipefail
source /ws/docker/env_robot.sh >/dev/null
source /ws/scripts/lib/zenoh_auth.sh
export RUST_LOG="$ZENOH_LOG_FILTER"
# authentication is mandatory: refuses to start without the secrets file
zenoh_auth_config /ws/config/zenoh_orin.json5 router /ws/.secrets/zenoh_auth /tmp/zenoh_orin.auth.json5 || exit 1
CMD=(zenoh-bridge-ros2dds -c /tmp/zenoh_orin.auth.json5 -d 0 --no-multicast-scouting)
echo "+ ${CMD[*]}   (CYCLONEDDS_URI=$CYCLONEDDS_URI)"
exec "${CMD[@]}"
