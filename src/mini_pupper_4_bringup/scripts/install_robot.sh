#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Install this workspace on the robot's Raspberry Pi (Ubuntu 24.04 with ROS 2 Jazzy) and prepare the Pi for
# start_robot.sh. Nothing moves. Needs internet and sudo. Run it from a clone of this repository on the Pi:
#   bash src/mini_pupper_4_bringup/scripts/install_robot.sh
#   DOMAIN=21 bash src/mini_pupper_4_bringup/scripts/install_robot.sh     # also save this robot's ROS domain
# It builds the workspace in MP4_WS (default ~/ros2_ws) from this clone's src/, installs the Python packages without
# their heavy extras (no PyTorch: the robot doesn't train) and MuJoCo (calibrate_robot.sh's policy export loads the
# robot's model) and the laptop link's bridge, gives this user a real-time priority limit, and turns Ubuntu's automatic
# updates off (KEEP_UPDATES=1 leaves them on). Log out and in afterwards.
set -u
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd "$HERE/../../.." && pwd)
MP4_WS=${MP4_WS:-~/ros2_ws}
[ -d "$REPO/src/mini_pupper_4_bringup" ] || { echo "FAIL: run this from a clone of the repository ($REPO has no src/)"; exit 1; }
set -x
set +u; source /opt/ros/jazzy/setup.bash; set -u   # ROS setup files use unset variables
sudo apt-get update
sudo apt-get install -y --no-install-recommends git python3-pip python3-numpy python3-vcstool python3-serial python3-colcon-common-extensions python3-rosdep \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-robot-localization ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher
python3 -m pip install --user --break-system-packages "mujoco==3.7.0" "numpy<2"   # keep the numpy ROS 2 Jazzy was built against
python3 -m pip install --user --break-system-packages --no-deps \
  "mp4-sim @ git+https://github.com/mangdangroboticsclub/mini_pupper_4_sim.git@v0.2.0" \
  "mp4-rl @ git+https://github.com/mangdangroboticsclub/mini_pupper_4_rl.git@64021d25e2c31798e64d59916ecb94ed6aa60041"
mkdir -p "$MP4_WS" && cd "$MP4_WS"
[ -e src ] || ln -s "$REPO/src" src
[ -d src/ldlidar_stl_ros ] || [ -d src/ldlidar_stl_ros2 ] || vcs import src < "$REPO/.devcontainer/minipupper.repos"   # the LD06 driver
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update; rosdep install --from-paths src --ignore-src -y --rosdistro jazzy \
  --skip-keys "gz_ros2_control ros_gz_bridge ros_gz_sim controller_manager joint_state_broadcaster joint_trajectory_controller rviz2"
MAKEFLAGS=-j2 colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF
set +u; source install/setup.bash; set -u
ros2 pkg list | grep -E 'mini_pupper_4|ldlidar'
ros2 pkg list | grep -qx ldlidar_stl_ros2 || echo 'FAIL: ldlidar_stl_ros2 not built (the lidar layer needs it)'
ros2 pkg list | grep -qx mini_pupper_4_nav_plugins || echo 'FAIL: mini_pupper_4_nav_plugins not built (the robot Nav2 files need it)'
python3 -c "import mp4_sim, mp4_rl, mujoco, serial; print('python packages ok')"
# The laptop link's bridge (zenoh-bridge-ros2dds, a pinned release): start_robot.sh runs it so that laptops can watch the
# robot and send goals (robot_link in the workshop image).
ZB=1.10.2; ZB_SHA256=af4ee9ee4b442a88dcff9051c56ff853025efbaf6ffb8405f7bc24a761b7b9da
mkdir -p ~/.local/bin
curl -fsSL -o /tmp/zenoh-bridge.zip "https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/releases/download/$ZB/zenoh-plugin-ros2dds-$ZB-aarch64-unknown-linux-gnu-standalone.zip" &&
  echo "$ZB_SHA256  /tmp/zenoh-bridge.zip" | sha256sum -c - &&
  python3 -c "import sys, zipfile; zipfile.ZipFile(sys.argv[1]).extract('zenoh-bridge-ros2dds', sys.argv[2])" /tmp/zenoh-bridge.zip ~/.local/bin &&
  chmod 755 ~/.local/bin/zenoh-bridge-ros2dds || echo 'FAIL: the laptop link bridge was not installed'
rm -f /tmp/zenoh-bridge.zip
# Real-time priority for the driver and the walker without sudo at every start: an rtprio limit for this user (with the
# Pi busy, a driver without it can miss the servo board's 100 ms watchdog). Applies to logins made after this: log out
# and in (and end any tmux server started before: tmux kill-server).
RT_FILE=/etc/security/limits.d/90-mp4-rtprio.conf
grep -qs "^$USER .*rtprio" $RT_FILE || echo "$USER - rtprio 60" | sudo tee $RT_FILE
# An automatic upgrade running during a start can take the Pi's last CPU, and the driver then misses the servo board.
# Reversible: sudo systemctl enable --now apt-daily.timer apt-daily-upgrade.timer update-notifier-download.timer
if [ "${KEEP_UPDATES:-0}" != 1 ]; then
  sudo systemctl disable --now apt-daily.timer apt-daily-upgrade.timer update-notifier-download.timer motd-news.timer \
    unattended-upgrades.service 2>&1 | tail -3
fi
# The robot's own settings, read by start_robot.sh when the terminal has none: the ROS domain (one per robot), the
# middleware, the discovery range. Kept if the file exists.
if [ -n "${DOMAIN:-}" ] && [ ! -f ~/.mp4_env ]; then
  cat > ~/.mp4_env <<ENV
export ROS_DOMAIN_ID=$DOMAIN
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ENV
fi
cat ~/.mp4_env 2>/dev/null || echo "no ~/.mp4_env: export ROS_DOMAIN_ID before each start, or run again with DOMAIN=NN"
set +x; echo "Done. Log out and in once (real-time priority limit), then once per robot: bash $HERE/calibrate_robot.sh; then: bash $HERE/start_robot.sh"
