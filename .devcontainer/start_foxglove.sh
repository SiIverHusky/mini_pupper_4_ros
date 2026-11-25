#!/bin/bash
# Start the ROS 2 Foxglove WebSocket bridge for browser visualization.
set -eo pipefail

FOXGLOVE_PORT=${FOXGLOVE_PORT:-8765}
LOG_FILE=${FOXGLOVE_LOG:-${HOME}/.ros/log/foxglove_bridge.log}

# ROS setup scripts reference optional variables that are intentionally unset.
# shellcheck disable=SC1090,SC1091
source "/opt/ros/${ROS_DISTRO}/setup.bash"
if [[ -f "${ROS_WORKSPACE}/install/setup.bash" ]]; then
    source "${ROS_WORKSPACE}/install/setup.bash"
fi
set -u

if pgrep -x foxglove_bridge > /dev/null; then
    echo "Foxglove bridge is already running on port ${FOXGLOVE_PORT}."
    exit 0
fi

mkdir -p "$(dirname "${LOG_FILE}")"
nohup ros2 launch foxglove_bridge foxglove_bridge_launch.xml \
    port:="${FOXGLOVE_PORT}" address:=0.0.0.0 \
    > "${LOG_FILE}" 2>&1 < /dev/null &

echo "Foxglove bridge starting on ws://localhost:${FOXGLOVE_PORT}."
echo "Log: ${LOG_FILE}"
