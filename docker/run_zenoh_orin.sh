#!/usr/bin/env bash
# Run INSIDE the container (docker/exec.sh): zenoh-bridge-ros2dds 1.10.2 for the laptop link. Foreground, stop with Ctrl-C.
# DDS side: CYCLONEDDS_URI = config/cyclonedds_orin.xml (eth0 only), domain 0. Zenoh side: router on tcp/192.168.1.164:7447 (Wi-Fi address only),
# no scouting, no outgoing connections, strict allow-list (config/zenoh_orin.json5). Never connects to the Jackal router 192.168.1.110:7447.
set -uo pipefail
source /ws/docker/env_robot.sh >/dev/null
export RUST_LOG="${RUST_LOG:-info}"
CMD=(zenoh-bridge-ros2dds -c /ws/config/zenoh_orin.json5 -d 0 --no-multicast-scouting)
echo "+ ${CMD[*]}   (CYCLONEDDS_URI=$CYCLONEDDS_URI)"
exec "${CMD[@]}"
