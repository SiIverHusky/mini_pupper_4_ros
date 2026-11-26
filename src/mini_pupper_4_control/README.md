# mini_pupper_4_control

Use this package to control the Mini Pupper 4+ quadruped in Gazebo with the
Stanford walking gait. The C++ node converts velocity commands into desired
joint trajectories for `ros2_control`; it does not drive physical motors.

## Prerequisites

Build and source the ROS 2 Jazzy workspace:

```bash
build_ws
source ~/ros2_ws/install/setup.bash
```

Open these desktops when using the Dev Container:

- Gazebo: <http://localhost:6080/vnc.html?autoconnect=true&resize=scale>
- RViz2: <http://localhost:6082/vnc.html?autoconnect=true&resize=scale>

## Start the walking stack

Stop other Gazebo launches, then run:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_control stanford.launch.py rviz:=true
```

The launch file starts Gazebo with `ros2_control`, spawns both joint
controllers, and runs `stanford_locomotion` with simulation time. Physics
starts immediately by default so the controllers can activate.

Check the controllers in another sourced terminal:

```bash
ros2 control list_controllers
```

Wait until `joint_state_broadcaster` and `joint_trajectory_controller` are
`active`.

### Set launch options

Show all options:

```bash
ros2 launch mini_pupper_4_control stanford.launch.py --show-args
```

Common options:

```bash
# Run without the Gazebo GUI
ros2 launch mini_pupper_4_control stanford.launch.py headless:=true

# Enable simulated LiDAR and ground-truth odometry
ros2 launch mini_pupper_4_control stanford.launch.py \
  lidar:=true odometry:=true

# Change the initial planar pose
ros2 launch mini_pupper_4_control stanford.launch.py \
  spawn_x:=1.0 spawn_y:=0.5 spawn_yaw:=0.0
```

Use `run_immediately:=false` only when pausing physics deliberately; activate
the controllers before expecting motion.

## Drive with the keyboard

Run in a second sourced terminal:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p speed:=0.08 -p turn:=0.5
```

Click this terminal to give it focus. Use the keys printed by the tool. Do not
type movement keys into the noVNC window.

## Drive through `/cmd_vel`

Publish a `geometry_msgs/msg/Twist` command:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.08}, angular: {z: 0.0}}"
```

The controller clamps commands to these limits:

| Field | Positive direction | Negative direction | Limit |
| --- | --- | --- | --- |
| `linear.x` | Forward | Backward | ±0.2 m/s |
| `linear.y` | Left | Right | ±0.2 m/s |
| `angular.z` | Counter-clockwise | Clockwise | ±2 rad/s |

Examples:

```bash
# Strafe left
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.05}, angular: {z: 0.0}}"

# Rotate counter-clockwise
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.5}}"

# Command zero velocity
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0}, angular: {z: 0.0}}"
```

Press **Ctrl-C** to stop a repeating publisher. Send commands more often than
the 0.5-second timeout for continuous motion. After a timeout, the controller
returns to its calibrated standing pose. An explicit zero command while
walking steps in place. Do not run multiple `/cmd_vel` commanders together.

## Configure the ROS 2 node

The executable accepts these node parameters:

| Parameter | Default | Use |
| --- | --- | --- |
| `command_timeout` | `0.5` | Seconds before an expired command returns the robot to stand. |
| `trajectory_topic` | `/joint_trajectory_controller/joint_trajectory` | JointTrajectory output topic. |

To override them, run the executable directly with an already configured robot
and active joint controllers:

```bash
ros2 run mini_pupper_4_control stanford_locomotion \
  --ros-args -p command_timeout:=0.5 \
  -p trajectory_topic:=/joint_trajectory_controller/joint_trajectory \
  -p use_sim_time:=true
```

Use a custom launch file to pass the same parameters when starting the node
with the rest of a stack. Read parameter values with:

```bash
ros2 param get /stanford_locomotion command_timeout
ros2 param get /stanford_locomotion trajectory_topic
```

Gait height and clearance default to 70 mm and 20 mm in
`include/mini_pupper_4_control/stanford_gait_controller.hpp`. Changing those
C++ defaults requires a rebuild. Test changes in simulation before considering
any hardware integration.

## Understand the command flow

The controller:

1. Receives `/cmd_vel`.
2. Clamps linear and yaw commands and rejects non-finite values.
3. Updates gait state on a 15 ms timer.
4. Converts four foot targets into 12 calibrated joint positions.
5. Publishes `trajectory_msgs/msg/JointTrajectory` to the configured topic.

The node is open-loop with respect to `/joint_states`; the joint trajectory
controller and Gazebo determine the resulting motion. Only one
`StanfordGaitController` instance may exist in a process.

Package components:

- `src/stanford_node.cpp`: ROS 2 subscriptions, timeout, timer, and publisher.
- `src/stanford_gait_controller.cpp`: command limits and joint conversion.
- `vendor/stanford_gait.cc`: gait generation.
- `vendor/stanford_kinematics.cc`: inverse kinematics.
- `launch/stanford.launch.py`: Gazebo and controller integration.

## Test the package

```bash
cd ~/ros2_ws
colcon test --packages-select mini_pupper_4_control
colcon test-result --verbose
```

## Troubleshoot

### Robot does not move

1. Unpause Gazebo physics.
2. Confirm both ROS 2 controllers are active.
3. Confirm `/cmd_vel` uses `geometry_msgs/msg/Twist` and is publishing
   repeatedly.
4. Stop competing command publishers.
5. Check the configured trajectory topic:

   ```bash
   ros2 param get /stanford_locomotion trajectory_topic
   ros2 topic info /joint_trajectory_controller/joint_trajectory
   ```

### RViz2 does not open

1. Pass `rviz:=true`.
2. Run `start_vnc` in the container.
3. Use an active `rviz_display`, normally `:100`.
4. Open or forward port `6082`.

### Controller spawners fail

Stop duplicate launches, wait for Gazebo's controller manager, and restart the
stack. Do not spawn the same controller twice.

### Motion looks unstable

1. Restore default C++ gait constants and node parameters.
2. Start with low linear and angular velocities.
3. Check for duplicate joint or velocity commanders.
4. Confirm the robot spawned above the ground without interpenetration.

See [PROVENANCE.md](PROVENANCE.md) for source attribution, license scope, and
controller integration details.
