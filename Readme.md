# Mini Pupper 4 ROS 2 Workshop Devcontainer

ROS 2 Jazzy development environment for Mini Pupper 4 workshops on Ubuntu 24.04.

The devcontainer configuration was originally obtained from
[Robotics-Content-Lab/ros2_devcontainer](https://github.com/Robotics-Content-Lab/ros2_devcontainer)
at upstream commit `d43e5777539b4df1ac4e639692098c7cf9268022`.

## Included environment

- ROS 2 Jazzy desktop, RViz, colcon, rosdep, and vcstool
- Foxglove Bridge for browser-based visualization
- Nav2, Slam Toolbox, Cartographer, robot_localization, and joystick support
- Gazebo Harmonic integration, ros2_control, and Mini Pupper controllers dependencies
- OpenCV, cv_bridge, Flask, serial, GPIO, audio, and tracking dependencies
- LD06 lidar driver imported from
  [mangdangroboticsclub/ldlidar_stl_ros2](https://github.com/mangdangroboticsclub/ldlidar_stl_ros2)

The dependency selection follows the Mini Pupper 4 ROS 2 workspace in
`../ros2jazzympv2`. Its application packages are not copied here yet; add them
under `src/` when adapting the workshop code.

## Prerequisites

- Linux host with Docker running
- Visual Studio Code with the **Dev Containers** extension

The default configuration uses host networking and needs no X11, `xhost`, or
GPU configuration.

## Start

1. Open this repository in Visual Studio Code.
2. Select **Dev Containers: Reopen in Container**.
3. Wait for the image build and workspace setup to finish.

The repository's `src/` directory is mounted at `/home/ros_user/ros2_ws/src`.
The setup imports third-party repositories, runs `rosdep`, and builds any ROS 2
packages found there. Build failures are reported instead of being ignored.

To rebuild after adding packages or changing dependencies:

```bash
build_ws
source ~/ros2_ws/install/setup.bash
```

## Visualize Mini Pupper 4+ (SKU2)

The finalized SKU2 URDF and meshes are in `src/mini_pupper_4_description`.
Finalized walker and get-up policy bundles are preserved in
`src/mini_pupper_4_policies`; they do not start any motor control.

Start the calibrated standing robot model:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_description visualization.launch.py
```

This publishes `/robot_description`, `/joint_states`, and `/tf`. In Foxglove,
add a **3D** panel, choose `base_link` as its reference frame, and select
`/robot_description` under **Robot description**. The standing pose comes from
the SKU2 calibration; no simulation or physical robot is required.

To use joint states from a robot driver or controller instead, launch with
`publish_joint_states:=false`.

## Browser visualization with Foxglove

The Foxglove WebSocket bridge starts automatically when the container starts.

1. Open [https://app.foxglove.dev](https://app.foxglove.dev) in a browser.
2. Select **Open connection** → **Foxglove WebSocket**.
3. Connect to `ws://localhost:8765`.
4. Open a ROS topic visualization such as a 3D panel, Image panel, or Plot.

If the browser runs on another machine, replace `localhost` with the Docker
host's IP address. Host networking exposes port `8765` directly, so no X11
display or port forwarding is required. Use this setup only on a trusted
network because the bridge does not provide authentication.

Useful commands inside the container:

```bash
start_foxglove                         # start if not already running
ros2 node list | grep foxglove        # verify the bridge node
cat ~/.ros/log/foxglove_bridge.log    # inspect startup/connection errors
pkill -x foxglove_bridge              # stop the bridge
```

After rebuilding packages while the bridge is running, restart it so newly
installed mesh packages are visible:

```bash
pkill -x foxglove_bridge
start_foxglove
```

Set `FOXGLOVE_PORT` in `.devcontainer/devcontainer.json` if port `8765` is
already in use, then use the matching browser URL.

## Connect to a Mini Pupper 4

The container uses `ROS_DOMAIN_ID=42` by default. Set the same domain on the
robot and host before opening the container, or choose another value:

```bash
export ROS_DOMAIN_ID=42
```

`ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` allows discovery of the robot over the
local network. Ensure both machines are on the same network and that the host
firewall permits ROS 2/DDS traffic.

Robot-specific devices are intentionally not mounted by default, so the same
container works on workshop PCs. UART, GPIO, camera, and Raspberry Pi system
configuration still need to be performed on the robot itself.

## Dependency updates

- System and ROS packages: `.devcontainer/Dockerfile.base`
- Python-only packages: `.devcontainer/requirements.txt`
- Third-party ROS repositories: `.devcontainer/minipupper.repos`

Rebuild without cache after changing these files: **Dev Containers: Rebuild
Container Without Cache**.
