# Mini Pupper 4+ ROS 2

Use this workspace to build ROS 2 Jazzy packages, simulate Mini Pupper 4+, and
connect to a physical robot. Run the software in the supplied Dev Containers;
no host ROS 2 installation is needed.

## Choose a task

| Task | Guide |
| --- | --- |
| Open the workspace and learn ROS 2 and noVNC | [ROS 2 and noVNC guide](docs/ros2_and_novnc_guide.md) |
| Drive the simulated robot and solve the maze | [Control and maze quickstart](docs/quickstart_control_and_maze.md) |
| Connect to a physical Mini Pupper | [Network setup](docs/cross_platform_and_robot_lan.md) |
| Visualize the robot model | [Description package](src/mini_pupper_4_description/README.md) |
| Configure Gazebo | [Gazebo package](src/mini_pupper_4_gazebo/README.md) |
| Control simulated walking | [Control package](src/mini_pupper_4_control/README.md) |
| Configure LiDAR, SLAM, or Nav2 | [Navigation package](src/mini_pupper_4_navigation/README.md) |
| Locate trained policy assets | [Policies package](src/mini_pupper_4_policies/README.md) |
| Simulate the maze in MuJoCo | [MuJoCo package](src/mini_pupper_4_mujoco/README.md) |
| Assemble the autonomy stack layer by layer | [Bringup package](src/mini_pupper_4_bringup/README.md) |
| Run the robot's servo board from ROS 2 | [Driver package](src/mini_pupper_4_driver/README.md) |
| Walk the robot on Nav2 goals with one command | [Robot start](src/mini_pupper_4_bringup/README.md#start-the-robot-with-one-command) |
| Check Nav2's progress on the SLAM map | [Nav2 plugins package](src/mini_pupper_4_nav_plugins/README.md) |
| Run the MuJoCo stack without VS Code | [Workshop image](#workshop-image) |

## 1. Install the required tools

Install:

- [Visual Studio Code](https://code.visualstudio.com/)
- Microsoft's **Dev Containers** extension
- Docker Desktop on Windows/macOS, or Docker Engine on Linux

Use a 64-bit Intel/AMD or ARM64 computer with enough memory for ROS 2 and
Gazebo. Keep Docker running while using the workspace.

## 2. Open the workspace

1. Clone and open this repository in VS Code.
2. Open the Command Palette.
3. Run **Dev Containers: Reopen in Container**.
4. Select **Mini Pupper 4 - Portable Simulation**.
5. Wait for the container build and `build_ws` command to finish.
6. Open **Terminal → New Terminal**.

For a physical robot, select a robot LAN profile instead and follow the
[network setup guide](docs/cross_platform_and_robot_lan.md).

The host `src/` directory is mounted at `/home/ros_user/ros2_ws/src`. Save
source files there so they remain available after rebuilding or removing the
container.

## 3. Verify the installation

Run in the container terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 pkg list
start_vnc
```

Open the desktops:

- Gazebo: <http://localhost:6080/vnc.html?autoconnect=true&resize=scale>
- RViz2: <http://localhost:6082/vnc.html?autoconnect=true&resize=scale>

If either page fails to load, forward TCP ports `6080` and `6082` in VS Code's
**Ports** panel. Use the local addresses shown there if VS Code selects
alternative ports.

Do not expose noVNC to an untrusted network. These desktops do not require a
password.

## 4. Start a simulation

Start Gazebo with RViz2:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_gazebo gazebo.launch.py \
  run_immediately:=true rviz:=true
```

Use the Gazebo tab to inspect the 3D world and the RViz2 tab to inspect the
robot model and transforms. Press **Ctrl-C** in the launch terminal to stop.

To make the robot walk, stop that launch and follow the
[control quickstart](docs/quickstart_control_and_maze.md).

To run the maze in MuJoCo instead, with the RL walker or the Stanford gait,
SLAM Toolbox and Nav2, see
[`mini_pupper_4_mujoco`](src/mini_pupper_4_mujoco/README.md).

## Workshop image

`.devcontainer/Dockerfile.workshop` builds an image for the MuJoCo stack alone:
ROS 2 Jazzy, MuJoCo, SLAM Toolbox, Nav2 and RViz2 in the browser, with this
workspace already built and no Gazebo. Build it from the repository root, for
your own computer or for both amd64 and arm64:

```bash
docker build -f .devcontainer/Dockerfile.workshop -t mp4-workshop .
docker buildx build --platform linux/amd64,linux/arm64 -f .devcontainer/Dockerfile.workshop -t mp4-workshop .
```

Start it and run the setup check, which starts the simulated robot and RViz2,
checks the simulator's topics and reports how fast this computer runs the
simulation:

```bash
docker run -it --rm -p 127.0.0.1:6082:6082 -e NOVNC_BIND=0.0.0.0 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST mp4-workshop
setup_check
```

`NOVNC_BIND=0.0.0.0` lets the browser on this computer reach the container's
desktop, and `-p 127.0.0.1:6082:6082` keeps it to this computer.
`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` keeps the container's ROS nodes to
themselves.

Then open <http://localhost:6082/vnc.html?autoconnect=true&resize=scale>: RViz2
shows a grid on a dark background, with the Displays panel on the left. Press
**Ctrl-C** to end the check.

## 5. Build after editing source

For normal source edits:

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

To import repositories, install declared dependencies, and rebuild everything:

```bash
build_ws
source ~/ros2_ws/install/setup.bash
```

Run tests for a changed package:

```bash
cd ~/ros2_ws
colcon test --packages-select package_name
colcon test-result --verbose
```

Replace `package_name` with the package being changed. Source
`~/ros2_ws/install/setup.bash` in every new terminal.

## 6. Rebuild after changing the container

Use **Dev Containers: Rebuild Container** after editing a Dockerfile or
`devcontainer.json`. Use **Rebuild Container Without Cache** when cached build
layers must also be replaced.

Do not add a fixed Docker `--name` to `runArgs`. A fixed name can prevent a new
container from being created while an old container still exists.

To remove a legacy container named `mp4_ros2_devcontainer`, close its VS Code
window and run these commands on the Docker host:

```bash
docker ps -a --filter 'name=^/mp4_ros2_devcontainer$'
docker stop mp4_ros2_devcontainer  # skip if already stopped
docker rm mp4_ros2_devcontainer
```

Back up unmounted container files before removal. Mounted `src/` files remain
on the host.

Stop the previous container before switching profiles. Robot LAN profiles use
host noVNC ports and cannot run alongside another container using those ports.

## 7. Update dependencies

Edit the file that matches the dependency type:

| Dependency | File |
| --- | --- |
| System or ROS package | `.devcontainer/Dockerfile.base` |
| Python package | `.devcontainer/requirements.txt` |
| Third-party ROS repository | `.devcontainer/minipupper.repos` |

Then run **Dev Containers: Rebuild Container Without Cache**. After the
container opens, verify the build:

```bash
build_ws
source ~/ros2_ws/install/setup.bash
```

## 8. Manage the browser desktops

Start or check both desktop services:

```bash
start_vnc
```

Inspect service logs when a desktop does not open:

```bash
cat ~/.ros/log/websockify.log
cat ~/.ros/log/rviz-websockify.log
cat ~/.ros/log/Xvfb.log
cat ~/.ros/log/rviz-Xvfb.log
```

Use `DISPLAY=:99` for the Gazebo desktop and `DISPLAY=:100` for the RViz2
desktop. Follow the [noVNC window controls](docs/ros2_and_novnc_guide.md#7-control-application-windows-in-novnc)
to move, resize, maximize, or close applications.

## 9. Prepare physical-robot operation

1. Follow the [network setup guide](docs/cross_platform_and_robot_lan.md).
2. Confirm incoming `/joint_states` and `/scan` samples before sending motion.
3. Use the robot's own base driver for odometry, transforms, `/cmd_vel`, and
   motor timeout handling.
4. Keep the robot supported and the surrounding area clear during initial
   tests.
5. Do not use the Gazebo Stanford controller as a physical motor driver.
