#!/bin/bash
# Build the mounted ROS 2 workspace and install its declared dependencies.
set -eo pipefail

ROS_WORKSPACE=${ROS_WORKSPACE:-${HOME}/ros2_ws}
THIRD_PARTY_REPOS=/usr/local/share/mp4-workshop/minipupper.repos

# ROS setup scripts reference optional variables that are intentionally unset.
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u

if [[ ! -d "${ROS_WORKSPACE}/src" ]]; then
    echo "Error: ROS 2 workspace not found at ${ROS_WORKSPACE}." >&2
    exit 1
fi

cd "${ROS_WORKSPACE}"

if [[ -f "${THIRD_PARTY_REPOS}" ]]; then
    echo "Importing Mini Pupper third-party packages..."
    vcs import src < "${THIRD_PARTY_REPOS}"
fi

echo "Installing ROS package dependencies..."
sudo apt-get update -qq
rosdep install --from-paths src --ignore-src -r -y

if compgen -G "src/*/package.xml" > /dev/null; then
    echo "Building ROS 2 workspace..."
    colcon build --symlink-install
else
    echo "No ROS 2 packages found in src; skipping colcon build."
fi
