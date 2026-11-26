# mini_pupper_4_navigation

Use this package to run LiDAR SLAM and Nav2 on the Mini Pupper 4+ maze in
Gazebo, or to connect the same navigation stack to a compatible physical robot.

## Prerequisites

Build and source the workspace:

```bash
build_ws
source ~/ros2_ws/install/setup.bash
```

Open the Gazebo and RViz2 desktops:

- Gazebo: <http://localhost:6080/vnc.html?autoconnect=true&resize=scale>
- RViz2: <http://localhost:6082/vnc.html?autoconnect=true&resize=scale>

## Start the simulated maze

Stop other Gazebo, locomotion, and manual command launches. Then run:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_navigation maze.launch.py
```

The launch file starts:

- Gazebo with `mini_pupper_4_gazebo/worlds/maze.sdf`;
- the Stanford controller at spawn position `(-0.55, 0.0)`;
- simulated LiDAR on `/scan` and ground-truth odometry on `/odom`;
- SLAM Toolbox and the bounded map publisher;
- Nav2 with simulation time;
- RViz2 on the configured RViz display.

Run Gazebo without its GUI if needed:

```bash
ros2 launch mini_pupper_4_navigation maze.launch.py headless:=true
```

Select another already running RViz2 display:

```bash
ros2 launch mini_pupper_4_navigation maze.launch.py rviz_display:=:100
```

The world uses the supplied `Obstacle Course C.stl` geometry, scaled from
millimetres to its actual 1.5 m by 0.75 m size. It includes the original ramps
and raised sections for both visualization and collision.

Check the stack in another sourced terminal:

```bash
ros2 lifecycle get /bt_navigator
ros2 control list_controllers
```

Continue when `/bt_navigator` reports `active [3]` and both joint controllers
are `active`.

## Navigate to a goal

### Set a goal in RViz2

1. Open RViz2 on port `6082`.
2. Set **Fixed Frame** to `map` if necessary.
3. Wait for the map and robot pose to appear.
4. Select **2D Goal Pose** in the toolbar.
5. Click the green exit on the raised right-hand platform near `(0.55, 0.0)`.
6. Drag to set the final heading and release.

Watch the planned path and robot pose in RViz2. Use Gazebo to inspect the 3D
scene.

### Run the guided route

After Nav2 is active, run:

```bash
source ~/ros2_ws/install/setup.bash
ros2 run mini_pupper_4_navigation navigate_maze.py
```

The action client sends a goal to the raised right-hand exit platform. Use
RViz2 to issue intermediate goals if the mapped ramps need manual guidance.
The goal has a 150-second timeout. Press **Ctrl-C** to cancel the active goal
and exit.

### Check route progress

```bash
ros2 action list -t
ros2 action info /navigate_to_pose
ros2 topic echo /odom --once
ros2 topic echo /plan --once
```

## Inspect and save the map

SLAM Toolbox publishes `/map`. `map_bounds.py` fits that map into fixed 6 m by
6 m bounds and republishes it as `/map_for_navigation` for Nav2's static layer.

Check the data:

```bash
ros2 topic hz /scan
ros2 topic echo /scan --once
ros2 topic echo /map --once --field info
ros2 topic echo /map_for_navigation --once --field info
```

Save the current SLAM map into the mounted host workspace:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/maze_map
```

This writes:

- `~/ros2_ws/src/maze_map.pgm`;
- `~/ros2_ws/src/maze_map.yaml`.

Move these files into a package or another project directory before committing
them.

## Run SLAM separately

Use `slam.launch.py` when Nav2 is managed by another launch:

```bash
ros2 launch mini_pupper_4_navigation slam.launch.py \
  start_lidar:=false use_sim_time:=true rviz:=true
```

Use `start_lidar:=false` when Gazebo or another driver already publishes
`/scan`. Set `use_sim_time` to match the robot or simulator clock.

## Start physical-robot navigation

Use the robot's own base, odometry, TF, and LiDAR support. Verify incoming data
before starting Nav2:

```bash
ros2 topic echo /joint_states --once
ros2 topic echo /odom --once
ros2 topic echo /scan --once
ros2 topic echo /tf --once
```

Start SLAM, the physical LD06 driver, and Nav2:

```bash
ros2 launch mini_pupper_4_navigation navigation.launch.py \
  port:=/dev/ttyAMA2 use_sim_time:=false rviz:=true
```

The default port is `/dev/ttyAMA2`. For a USB adapter:

```bash
ros2 launch mini_pupper_4_navigation navigation.launch.py \
  port:=/dev/ttyUSB0 use_sim_time:=false rviz:=true
```

When the LiDAR driver is already running:

```bash
ros2 launch mini_pupper_4_navigation navigation.launch.py \
  start_lidar:=false use_sim_time:=false rviz:=true
```

The robot base must provide:

- `/joint_states` for `robot_state_publisher`;
- `/odom` and `odom -> base_link` TF;
- a `geometry_msgs/msg/Twist` command input compatible with `/cmd_vel`;
- an independent motor timeout.

Do not start duplicate base, odometry, TF, or LiDAR publishers.

## Run the LD06 driver separately

On a Linux host with the LiDAR attached:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_navigation lidar.launch.py port:=/dev/ttyUSB0
```

The driver uses:

- package `ldlidar_stl_ros2`;
- executable `ldlidar_stl_ros2_node`;
- product `LDLiDAR_LD06`;
- topic `/scan`;
- frame `lidar_link`;
- baud rate `230400`.

The launch file also publishes static `base_link -> lidar_link` TF. Avoid a
duplicate static transform when another robot description provides it.

The portable Dev Container does not map physical serial devices. Use the Linux
robot LAN profile or run the driver on the robot. Follow the
[network setup guide](../../docs/cross_platform_and_robot_lan.md).

Check the scan frame:

```bash
ros2 topic echo /scan --once --field header
```

## Configure Nav2 and collision stopping

Edit `config/nav2.yaml`, then rebuild and restart the stack:

```bash
build_ws
source ~/ros2_ws/install/setup.bash
```

The configuration includes:

- holonomic DWB control with forward, lateral, and yaw commands;
- AMCL using `/scan`;
- Smac 2D planning;
- a velocity smoother;
- parameters for an optional Collision Monitor;
- fixed 6 m global costmap bounds using `/map_for_navigation`.

The supplied launch files do not start Collision Monitor. Do not rely on its
configuration for protection unless you start and activate it separately.

To enable Collision Monitor for simulation, keep Nav2 running and use another
sourced terminal:

```bash
ros2 run nav2_collision_monitor collision_monitor --ros-args \
  --params-file ~/ros2_ws/src/mini_pupper_4_navigation/config/nav2.yaml \
  -p use_sim_time:=true
```

For a physical robot, omit `-p use_sim_time:=true` or set it to `false`.
Configure and activate the lifecycle node:

```bash
ros2 lifecycle set /collision_monitor configure
ros2 lifecycle set /collision_monitor activate
ros2 lifecycle get /collision_monitor
```

Continue only when it reports `active [3]`. When active, Collision Monitor
reads `cmd_vel_smoothed` and writes `cmd_vel`. Its stop polygon is:

```text
[[0.16, 0.10], [0.16, -0.10], [-0.14, -0.10], [-0.14, 0.10]]
```

It uses `base_link`, `odom`, `/scan`, and `base_shift_correction: true`. Source
and stop-publication timeouts are both 2.0 seconds. It cannot stop another
publisher that writes directly to `/cmd_vel`. Keep the robot base's motor
timeout independent of these ROS 2 settings.

Collision Monitor is not an emergency stop. Before moving hardware:

1. Support the robot and clear its surroundings.
2. Confirm `/joint_states`, `/odom`, TF, and `/scan` are live.
3. Confirm the base accepts `/cmd_vel` or adjust `cmd_vel_out_topic`.
4. Test the base's independent motor timeout.
5. Run only one motion commander.
6. Provide a physical emergency stop.

## Test the package

```bash
cd ~/ros2_ws
colcon test --packages-select mini_pupper_4_navigation
colcon test-result --verbose
```

## Package contents

- `launch/maze.launch.py`: simulated maze, Stanford controller, SLAM, and Nav2.
- `launch/navigation.launch.py`: SLAM, optional physical LiDAR, and Nav2.
- `launch/slam.launch.py`: SLAM Toolbox, bounded map publisher, and optional
  LiDAR/RViz2.
- `launch/lidar.launch.py`: LD06 driver and static LiDAR TF.
- `mini_pupper_4_navigation/navigate_maze.py`: guided NavigateToPose route.
- `mini_pupper_4_navigation/map_bounds.py`: fixed-bound map republisher.
- `config/nav2.yaml`: Nav2 and collision-monitor configuration.
- `config/slam_toolbox.yaml`: SLAM configuration.
- `rviz/maze.rviz`: RViz2 maze configuration.

## Troubleshoot

### Nav2 never becomes active

1. Check `/bt_navigator` with `ros2 lifecycle get`.
2. Check `/scan`, `/odom`, TF, `/map`, and `/map_for_navigation`.
3. Stop duplicate robot or sensor launches.
4. Inspect the launch terminal for lifecycle and plugin errors.

### Robot does not follow a goal

1. Confirm both joint controllers are active.
2. Confirm the robot is localized in `map`.
3. Confirm no other node publishes `/cmd_vel`.
4. Confirm Gazebo physics is unpaused.
5. If you enabled Collision Monitor, inspect its lifecycle state and stop
   events.

### LiDAR does not appear

1. For simulation, use `maze.launch.py` or set `lidar:=true` on the Gazebo
   launch.
2. For hardware, check the serial path, baud rate `230400`, permissions, and
   device power.
3. Confirm `lidar_link` connects to the robot TF tree.

### Commands expire

Check publisher rates, velocity-smoother timeout, and the robot base's motor
timeout. If enabled, also check Collision Monitor state. Do not extend safety
timeouts without reviewing the complete motion system.

See [PROVENANCE.md](PROVENANCE.md) for source attribution and license scope.
