#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-83}"
export GZ_PARTITION="${GZ_PARTITION:-baja_slam}"
if [[ ${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp} == rmw_fastrtps* &&
      ${BAJA_FASTDDS_LARGE_DATA:-1} != 0 &&
      -z ${FASTRTPS_DEFAULT_PROFILES_FILE:-} && -z ${FASTDDS_DEFAULT_PROFILES_FILE:-} ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/src/baja_perception_sim/config/fastdds_large_data.xml"
fi
export ROS_LOG_DIR="$PWD/log/ros"
mkdir -p "$ROS_LOG_DIR"
exec ros2 launch baja_demo_slam mapping.launch.py start_simulation:=true "$@"
