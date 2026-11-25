# Mini Pupper 4 ROS 2 Workshop Devcontainer

ROS 2 Jazzy development environment for Mini Pupper 4 workshops on Linux, Windows, and macOS.

**New here? See [Quick guide: robot control and maze navigation](docs/quickstart_control_and_maze.md).**

The devcontainer configuration was originally obtained from
[Robotics-Content-Lab/ros2_devcontainer](https://github.com/Robotics-Content-Lab/ros2_devcontainer)
at upstream commit `d43e5777539b4df1ac4e639692098c7cf9268022`.

## Included environment

- ROS 2 Jazzy desktop, colcon, rosdep, and vcstool
- Separate browser desktops for Gazebo Harmonic and preconfigured RViz2
- Nav2, Slam Toolbox, Cartographer, robot_localization, and joystick support
- Gazebo Harmonic integration, ros2_control, and the official SKU2 Stanford trot controller
- OpenCV, cv_bridge, Flask, serial, GPIO, audio, and tracking dependencies
- LD06 lidar driver imported from
  [mangdangroboticsclub/ldlidar_stl_ros2](https://github.com/mangdangroboticsclub/ldlidar_stl_ros2)

The dependency selection follows the Mini Pupper 4 ROS 2 workspace in
`../ros2jazzympv2`. The workshop packages under `src/` adapt its proven hardware
settings and add Gazebo equivalents without copying its legacy application code.

## Prerequisites

- Visual Studio Code with the **Dev Containers** extension
- Docker Desktop on Windows/macOS, or Docker Engine on Linux
- A 64-bit Intel/AMD or ARM64 computer with sufficient memory for ROS 2 and Gazebo

The default profile uses portable bridge networking. Gazebo and RViz2 render
through virtual X11 displays with Mesa software rendering; no host X11, `xhost`,
GPU, or ROS 2 host installation is required. Physical-robot networking uses a
separate profile; see [Cross-platform setup and robot LAN](docs/cross_platform_and_robot_lan.md).

## Start

1. Open this repository in Visual Studio Code.
2. Select **Dev Containers: Reopen in Container**.
3. Choose **Mini Pupper 4 - Portable Simulation** for normal workshop simulation.
4. Wait for the image build and workspace setup to finish.

The repository's `src/` directory is mounted at `/home/ros_user/ros2_ws/src`.
The setup imports third-party repositories, runs `rosdep`, and builds any ROS 2
packages found there. Build failures are reported instead of being ignored.

To rebuild after adding packages or changing dependencies:

```bash
build_ws
source ~/ros2_ws/install/setup.bash
```

## Browser desktop: Gazebo and RViz2

Two independent virtual desktops start automatically when the container starts:

- **Gazebo:** <http://localhost:6080/vnc.html?autoconnect=true&resize=scale> (`DISPLAY=:99`)
- **RViz2:** <http://localhost:6082/vnc.html?autoconnect=true&resize=scale> (`DISPLAY=:100`)

Open them in separate browser tabs. Each has its own Xvfb, Openbox, VNC server,
and noVNC proxy, so no in-container window arrangement is needed.

In the portable profile, VS Code forwards both ports to your local machine. If
necessary, add TCP ports `6080` and `6082` in VS Code's **Ports** panel. Hardware
profiles bind noVNC to host loopback; forward those ports when using a remote
Docker host. Do not expose these unauthenticated desktops to an untrusted
network.

### Gazebo Harmonic

Start Mini Pupper 4+ in Gazebo from a VS Code container terminal:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_gazebo gazebo.launch.py
```

The Gazebo window appears in the primary noVNC desktop on port `6080`. When
enabled, RViz2 opens on its own desktop on port `6082`. The included world has a
ground plane, directional lighting, and physics. Simulation starts **paused** so
the uncontrolled robot does not fall. Inspect the model, then press Play when
desired. To start physics immediately or open RViz2 beside Gazebo:

```bash
ros2 launch mini_pupper_4_gazebo gazebo.launch.py \
  run_immediately:=true rviz:=true
```

This launch publishes `/clock`, `/joint_states`, `/robot_description`, and `/tf`.
It provides model visualization without motion controllers by default.

### Stanford locomotion

Run the official Mini Pupper firmware's classical Stanford trot in Gazebo:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_control stanford.launch.py rviz:=true
```

Gazebo starts physics immediately so `ros2_control` can activate. After both
controllers report active, publish velocity commands from another sourced
terminal:

```bash
# Forward at 0.08 m/s; Ctrl-C stops publishing
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.08}, angular: {z: 0.0}}"
```

`linear.x` controls forward/backward motion, `linear.y` lateral motion, and
`angular.z` yaw. Limits are ±0.2 m/s and ±2 rad/s. Commands older than 0.5
seconds expire and the robot returns to its calibrated stand. Pass
`run_immediately:=false` only if you intend to activate the controllers manually
after starting physics; paused simulation prevents normal activation.

This is Gazebo-only control; it does not drive real actuators. The finalized
MuJoCo PPO policies remain separate assets and do not run in this controller.

### LiDAR maze SLAM and navigation

Run the complete simulated workshop:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_navigation maze.launch.py
```

Gazebo opens on port `6080`; RViz2 opens on port `6082`. The robot starts near
`(-1.6, -1.6)`. Use **2D Goal Pose** in RViz2 to navigate to the green exit near
`(1.6, -1.6)`. This launch starts the LD06-equivalent scanner, ground-truth
odometry, SLAM Toolbox, Nav2, and Stanford locomotion. The global costmap
uses a fixed 6 m window so the initially unmapped exit remains a valid goal;
SLAM map corrections are copied into that window without resizing it.
For a guided demonstration through four corridor waypoints, run
`ros2 run mini_pupper_4_navigation navigate_maze.py` after Nav2 becomes active.

For a physical LD06, expose its serial device to the container and follow
`src/mini_pupper_4_navigation/README.md`. The default port is `/dev/ttyAMA2`;
USB adapters normally use `/dev/ttyUSB0`. Physical hardware requires on-robot
validation and an external base that provides odometry/TF, accepts `/cmd_vel`,
and stops motors when commands time out.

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
start_vnc                            # idempotently start both noVNC desktops
cat ~/.ros/log/websockify.log       # Gazebo noVNC proxy log
cat ~/.ros/log/rviz-websockify.log  # RViz2 noVNC proxy log
cat ~/.ros/log/Xvfb.log             # Gazebo virtual display log
cat ~/.ros/log/rviz-Xvfb.log        # RViz2 virtual display log
```

Set `NOVNC_PORT`, `RVIZ_NOVNC_PORT`, `VNC_PORT`, `RVIZ_VNC_PORT`, or
`VNC_RESOLUTION` in `.devcontainer/devcontainer.json` if the defaults conflict
with other services. `DISPLAY=:99`, `RVIZ_DISPLAY=:100`, and
`LIBGL_ALWAYS_SOFTWARE=1` are already configured. Override the launch argument
`rviz_display` only when also starting a desktop on that display. Display `:99`
and `:100` intentionally avoid the host's usual `:0` X server when host
networking shares abstract X11 sockets.

## Mini Pupper 4+ model and policy assets

The finalized SKU2 URDF and meshes are in `src/mini_pupper_4_description`.
Finalized walker and get-up policy bundles are preserved in
`src/mini_pupper_4_policies`; they do not start any motor control.

## Connect to a Mini Pupper 4

The computer and robot must share a LAN and `ROS_DOMAIN_ID` (default `42`). Use
**Linux Robot LAN** on native Linux or inside a bridged Linux VM. An
experimental **Docker Desktop Robot LAN** profile is also provided for
Windows/macOS; it requires Docker Desktop host networking plus explicit
`MP4_ROBOT_IP` and `MP4_HOST_IP` addresses.

See [Cross-platform setup and physical-robot LAN](docs/cross_platform_and_robot_lan.md)
for profile selection, PowerShell/shell setup, firewall checks, and read-only
discovery tests before sending motion commands.

Robot UART, GPIO, camera, and Raspberry Pi system configuration remain on the
robot itself. Directly attached serial devices are intentionally not mounted
into the portable container.

## Dependency updates

- System and ROS packages: `.devcontainer/Dockerfile.base`
- Python-only packages: `.devcontainer/requirements.txt`
- Third-party ROS repositories: `.devcontainer/minipupper.repos`

Rebuild without cache after changing these files: **Dev Containers: Rebuild
Container Without Cache**.
