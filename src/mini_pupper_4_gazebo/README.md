# mini_pupper_4_gazebo

Use this package to run the Mini Pupper 4+ in Gazebo Sim with ROS 2 Jazzy.
Start the basic launch to inspect the model. Start the Stanford or maze launch
for controlled locomotion.

## Prerequisites

Build and source the workspace:

```bash
build_ws
source ~/ros2_ws/install/setup.bash
```

For browser access, open Gazebo at:

<http://localhost:6080/vnc.html?autoconnect=true&resize=scale>

## Start Gazebo

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_gazebo gazebo.launch.py
```

The launch file:

- starts Gazebo with `worlds/mini_pupper_4.sdf`;
- loads `urdf/mini_pupper_4_gazebo.urdf.xacro` through
  `robot_state_publisher`;
- spawns `mini_pupper_4_plus` at height 0.25 m;
- bridges `/clock` and, without `ros2_control`, `/joint_states`;
- leaves physics paused by default.

Press **Play** in Gazebo to start physics. The basic launch does not start a
locomotion controller.

## Start with walking controls

Use the walking stack directly:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_control stanford.launch.py rviz:=true
```

Alternatively enable only the Gazebo controllers:

```bash
ros2 launch mini_pupper_4_gazebo gazebo.launch.py \
  controllers:=true run_immediately:=true rviz:=true
```

The second command activates the joint controllers but does not start
`stanford_locomotion`. Send joint trajectories or add a separate gait node.
Do not launch both walking stacks together.

## Set launch options

Show available arguments:

```bash
ros2 launch mini_pupper_4_gazebo gazebo.launch.py --show-args
```

| Argument | Default | Use |
| --- | --- | --- |
| `world` | `worlds/mini_pupper_4.sdf` | Select a world name or absolute SDF path. |
| `world_name` | `mini_pupper_4` | Set the world name used by the model spawner. |
| `run_immediately` | `false` | Start physics immediately; otherwise start paused. |
| `controllers` | `false` | Enable `ros2_control` and spawn joint controllers. |
| `rviz` | `false` | Open RViz2 with the description package configuration. |
| `headless` | `false` | Run only the Gazebo server without its GUI. |
| `lidar` | `false` | Attach a simulated LD06 and bridge `/scan`. |
| `odometry` | `false` | Publish ground-truth `/odom` and `odom -> base_link` TF. |
| `spawn_x`, `spawn_y` | `0.0` | Set the initial planar position. |
| `spawn_yaw` | `0.0` | Set initial yaw. |
| `rviz_display` | `RVIZ_DISPLAY` or `:100` | Select the RViz2 X display. |

The spawn height is fixed at 0.25 m in the launch file. ROS nodes in this
launch use simulation time.

Examples:

```bash
# Start the maze world directly with its installed absolute path
MAZE_WORLD="$(ros2 pkg prefix --share mini_pupper_4_gazebo)/worlds/maze.sdf"
ros2 launch mini_pupper_4_gazebo gazebo.launch.py \
  world:="$MAZE_WORLD" world_name:=mini_pupper_4_maze run_immediately:=true \
  spawn_x:=-0.55 spawn_y:=0.0

# Run a headless simulation
ros2 launch mini_pupper_4_gazebo gazebo.launch.py \
  headless:=true run_immediately:=true

# Spawn at another position with LiDAR and odometry
ros2 launch mini_pupper_4_gazebo gazebo.launch.py \
  lidar:=true odometry:=true spawn_x:=1.0 spawn_y:=2.0

# Enable joint controllers
ros2 launch mini_pupper_4_gazebo gazebo.launch.py \
  controllers:=true run_immediately:=true
```

The maze world imports `meshes/obstacle_course_c.stl` as matching visual and
collision geometry. The source STL uses millimetres; the world scales it to
1.5 m by 0.75 m and centers it at the origin. Its walls, ramps, and raised
platforms are preserved.

For the complete maze with SLAM and Nav2, use:

```bash
ros2 launch mini_pupper_4_navigation maze.launch.py
```

## Customize the world or robot model

World files are in `worlds/`. Set `world` to the SDF path and `world_name` to
the `<world name="...">` value used by that file.

The robot model is `urdf/mini_pupper_4_gazebo.urdf.xacro`. Its Xacro arguments
`use_ros2_control`, `lidar`, and `odometry` receive the corresponding launch
values. Inspect a processed model with:

```bash
xacro src/mini_pupper_4_gazebo/urdf/mini_pupper_4_gazebo.urdf.xacro \
  use_ros2_control:=true lidar:=true odometry:=true
```

Run this command from the host checkout only when `xacro` is installed there;
otherwise use the corresponding path under `~/ros2_ws/src/` in the container.

## Connect a physical LD06

The `lidar` launch option is simulated. For physical hardware, use a Linux host
with direct serial access and run:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_navigation lidar.launch.py port:=/dev/ttyUSB0
```

The driver uses 230400 baud. Select the actual device, commonly
`/dev/ttyAMA2` on the robot or `/dev/ttyUSB0` for a USB adapter, and set only
its required permissions. Follow the
[network setup guide](../../docs/cross_platform_and_robot_lan.md) before
connecting hardware.

## Inspect simulation data

In another sourced terminal:

```bash
ros2 topic list -t
ros2 topic echo /joint_states --once
ros2 topic echo /clock --once
```

When enabled:

```bash
ros2 topic echo /scan --once
ros2 topic echo /odom --once
ros2 topic echo /tf --once
```

Check active controllers when `controllers:=true`:

```bash
ros2 control list_controllers
```

## Test the package

```bash
cd ~/ros2_ws
colcon test --packages-select mini_pupper_4_gazebo
colcon test-result --verbose
```

## Troubleshoot

### Robot falls or drifts when physics starts

1. Start paused and inspect the spawn pose.
2. Confirm the robot is above the ground without interpenetration.
3. For walking, use `stanford.launch.py` and wait for its controllers.
4. Start with low velocity commands.

### GUI is blank

1. Run `start_vnc` in the container.
2. Open or forward port `6080`.
3. Stop duplicate Gazebo processes before relaunching.

### `/scan` or `/odom` is missing

Set `lidar:=true` or `odometry:=true`. Check the bridge output and robot Xacro
for the corresponding sensor or plugin.

### Controller topics are missing

Set `controllers:=true` or use `stanford.launch.py`. Run
`ros2 control list_controllers` and wait for both controllers to activate.

See [PROVENANCE.md](PROVENANCE.md) for source attribution and license scope.
