# Mini Pupper 4 ROS 2 Workshop Devcontainer

ROS 2 Jazzy development environment for Mini Pupper 4 workshops on Ubuntu 24.04.

The devcontainer configuration was originally obtained from
[Robotics-Content-Lab/ros2_devcontainer](https://github.com/Robotics-Content-Lab/ros2_devcontainer)
at upstream commit `d43e5777539b4df1ac4e639692098c7cf9268022`.

## Included environment

- ROS 2 Jazzy desktop, colcon, rosdep, and vcstool
- Browser desktop with noVNC, Gazebo Harmonic, and preconfigured RViz2
- Foxglove Bridge for optional lightweight browser visualization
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

The default configuration uses host networking. Gazebo and RViz2 render through
a virtual X11 display with Mesa software rendering; no host X11, `xhost`, or GPU
configuration is required.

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

## Browser desktop: Gazebo and RViz2

The virtual desktop starts automatically when the container starts. Open:

<http://localhost:6080/vnc.html?autoconnect=true&resize=scale>

The noVNC page listens on host loopback by default. If VS Code is connected to a
remote Docker host, forward TCP port `6080` or use an SSH tunnel before opening
the URL. Do not expose this unauthenticated desktop to an untrusted network.

### Gazebo Harmonic

Start Mini Pupper 4+ in Gazebo from a VS Code container terminal:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_gazebo gazebo.launch.py
```

The Gazebo window appears in the noVNC desktop. The included world has a
ground plane, directional lighting, and physics. Simulation starts **paused** so
the uncontrolled robot does not fall. Inspect the model, then press Play when
desired. To start physics immediately or open RViz2 beside Gazebo:

```bash
ros2 launch mini_pupper_4_gazebo gazebo.launch.py \
  run_immediately:=true rviz:=true
```

This launch publishes `/clock`, `/joint_states`, `/robot_description`, and `/tf`.
It currently provides visualization and joint-state integration, not stable
locomotion. The finalized MuJoCo PPO policies still need a Gazebo/ros2_control
adapter before they can drive this simulation.

### RViz2 with the calibrated standing pose

For ROS visualization without physics, run this instead of the Gazebo launch:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_description visualization.launch.py rviz:=true
```

The preconfigured RViz2 view uses `base_link`, `/robot_description`, and the
calibrated standing joint states. This same launch also works with a real robot:
set `publish_joint_states:=false` when its driver supplies `/joint_states`.

### Desktop service management

```bash
start_vnc                         # idempotently start Xvfb, Openbox, VNC/noVNC
cat ~/.ros/log/websockify.log    # noVNC proxy log
cat ~/.ros/log/Xvfb.log          # virtual display log
```

Set `NOVNC_PORT`, `VNC_PORT`, or `VNC_RESOLUTION` in
`.devcontainer/devcontainer.json` if the defaults conflict with other services.
`DISPLAY=:99` and `LIBGL_ALWAYS_SOFTWARE=1` are already configured. Display
`:99` intentionally avoids the host's usual `:0` X server when host networking
shares abstract X11 sockets.

## Visualize Mini Pupper 4+ in Foxglove

The finalized SKU2 URDF and meshes are in `src/mini_pupper_4_description`.
Finalized walker and get-up policy bundles are preserved in
`src/mini_pupper_4_policies`; they do not start any motor control.

Start the calibrated standing robot model:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_description visualization.launch.py
```

This publishes `/robot_description`, `/joint_states`, and `/tf`. In Foxglove,
add a **3D** panel, choose `base_link` as its reference frame, and enable the
`/robot_description` topic's eye icon under **Topics**. The standing pose comes
from the SKU2 calibration; no simulation or physical robot is required. Hide
the large joint arrows by setting **Show axis → Off** in the robot topic's
settings.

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
