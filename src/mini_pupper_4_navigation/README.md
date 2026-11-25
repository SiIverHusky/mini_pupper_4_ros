# Mini Pupper 4+ LiDAR, SLAM, and navigation

Uses the same **LDROBOT LD06** as Mini Pupper 2: 230400 baud, `/scan`, and
`lidar_link`. The mounting transform comes from the measured Mini Pupper 4
configuration in `ros2jazzympv2`; the finalized SKU2 URDF remains unchanged.

## Gazebo maze workshop

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_navigation maze.launch.py
```

This starts Gazebo, Stanford locomotion, simulated LD06 scans, ground-truth
odometry, SLAM Toolbox, Nav2, and RViz2. Gazebo is on noVNC port 6080 and RViz2
on port 6082. Use **2D Goal Pose** in RViz2 to request a destination. The green
marker near `(1.6, -1.6)` is the maze exit; the robot starts near
`(-1.6, -1.6)`. For a guided demonstration through four waypoints, run this
after Nav2 becomes active:

```bash
ros2 run mini_pupper_4_navigation navigate_maze.py
```

`Ctrl-C` or `SIGTERM` cancels the active Nav2 goal and waits for cancellation
before exiting.

The simulated sensor uses the LD06's 0.12–8 m SLAM range and approximately
10 Hz update rate. Odometry is ground truth in simulation, not a gait estimator.
The maze has a broad U-shaped route and 5 ms physics steps for software-only
workshop PCs. Nav2 uses a fixed 6 m square map window centered at the origin;
`map_bounds.py` republishes SLAM's growing map into `/map_for_navigation`, so
map corrections update the static costmap without shrinking goal bounds.

## Physical LD06

Expose the serial device to the container. Add the appropriate entry to
`.devcontainer/devcontainer.json` under `runArgs`, then rebuild the container:

```jsonc
"--device=/dev/ttyAMA2:/dev/ttyAMA2"
```

Use `/dev/ttyUSB0:/dev/ttyUSB0` for a USB adapter. Do not add a missing device
unconditionally on workshop PCs without a lidar. Then run:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_navigation lidar.launch.py port:=/dev/ttyAMA2
ros2 topic hz /scan
ros2 topic echo /scan --once
```

For a CP210x USB adapter, use `port:=/dev/ttyUSB0` or `/dev/ldlidar`. On a
Raspberry Pi 5, the robot UART setup must enable `uart2-pi5`; the container user
must have read/write access to the device. Do not use the upstream stock launch
unchanged: it selects `/dev/ttyUSB0` and a generic `base_laser` transform.

To run SLAM and Nav2 with an external robot base:

```bash
ros2 launch mini_pupper_4_navigation navigation.launch.py \
  start_lidar:=true port:=/dev/ttyAMA2 rviz:=true
```

The external base must publish `/odom`, `odom -> base_link` TF, and the robot
joint states. It must also subscribe to `/cmd_vel`
(`geometry_msgs/msg/Twist`), enforce a command timeout, and stop its motors when
commands cease. Collision Monitor only gates this software topic; it is not an
independent motor emergency stop. The Gazebo-only Stanford controller does not
drive real motors. This package has been integration-tested in Gazebo; a
physical LD06 and base still require on-robot verification.

Save a completed map with:

```bash
ros2 run nav2_map_server map_saver_cli -f maze_map
```
