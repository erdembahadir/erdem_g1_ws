# Sourced INSIDE the container (docker/exec.sh uses it as bash --rcfile). Observer environment for the real G1: Jazzy + /ws/install, CycloneDDS.
source /opt/ros/jazzy/setup.bash
[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export CYCLONEDDS_URI=file:///ws/config/cyclonedds_orin.xml
unset ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE ROS_STATIC_PEERS ZENOH_CONFIG_OVERRIDE
export PS1="[g1-orin] \u@\h:\w\$ "
echo "g1-orin: ROS $ROS_DISTRO, RMW $RMW_IMPLEMENTATION, domain $ROS_DOMAIN_ID, CYCLONEDDS_URI $CYCLONEDDS_URI"
echo "g1-orin: OBSERVER ONLY. Nothing here may publish /lowcmd, /arm_sdk, /dex3/*/cmd or /api/* (bridge: output_mode:=none)."
