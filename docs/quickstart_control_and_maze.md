# Quick guide: robot control and maze navigation

These commands control the **Mini Pupper 4+ in Gazebo**. The Stanford
controller in this repository does not drive physical robot motors.

## 1. Open the environment

Open the repository in its devcontainer, then open a VS Code terminal. Every
new terminal needs the workspace overlay:

```bash
source ~/ros2_ws/install/setup.bash
```

If packages are missing after a source change:

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Browser desktops:

| Application | URL |
| --- | --- |
| Gazebo | http://localhost:6080/vnc.html?autoconnect=true&resize=scale |
| RViz2 | http://localhost:6082/vnc.html?autoconnect=true&resize=scale |

For a remote Docker host, forward TCP ports **6080** and **6082** in VS Code.

## 2. Drive the robot manually

Stop other Gazebo launches first. Start the standing robot and Stanford trot
controller:

```bash
ros2 launch mini_pupper_4_control stanford.launch.py rviz:=true
```

Gazebo starts unpaused with this launch file. Use the browser links above to
watch the robot.

### Keyboard control

In a second devcontainer terminal:

```bash
source ~/ros2_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p speed:=0.08 -p turn:=0.5
```

Use the keys printed by the program. Lowercase `i` and `,` move forward and
backward; `j` and `l` rotate. Hold Shift with movement keys for lateral motion.
Space stops; `q`/`z` adjust speed; Ctrl-C exits.

### ROS 2 topic control

The controller consumes `geometry_msgs/msg/Twist` on `/cmd_vel`.

```bash
# Forward
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.08}, angular: {z: 0.0}}"

# Strafe left
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.05}, angular: {z: 0.0}}"

# Rotate counter-clockwise
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.5}}"
```

Run only one command publisher at a time. Press **Ctrl-C** to stop publishing.
The controller returns to standing after 0.5 seconds without a command.
Commands are clamped to ±0.2 m/s and ±2 rad/s.

Useful checks:

```bash
ros2 topic echo /joint_states --once
ros2 control list_controllers
ros2 topic echo /cmd_vel --once
```

## 3. Run the LiDAR maze

Stop the manual-control launch before starting the maze; both use Gazebo and
`/cmd_vel`. Start the complete stack:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_navigation maze.launch.py
```

This starts Gazebo, Stanford locomotion, simulated LD06, odometry, SLAM
Toolbox, Nav2, and RViz2. Wait for Nav2 to finish activating:

```bash
ros2 lifecycle get /bt_navigator
# Expected: active [3]
```

### Option A: choose a goal in RViz2

1. Open the RViz2 desktop on port **6082**.
2. Keep the fixed frame set to `map`.
3. Select **2D Goal Pose** in the toolbar.
4. Click the destination and drag to set the final heading.
5. Watch the plan and robot motion. The green exit marker is near
   `(1.6, -1.6)`; the robot starts near `(-1.6, -1.6)`.

Use the Gazebo desktop on port **6080** for the 3D view and RViz2 for the map,
laser scan, costmaps, and path.

### Option B: run the complete guided route

After Nav2 becomes active:

```bash
ros2 run mini_pupper_4_navigation navigate_maze.py
```

The runner follows four waypoints around the central wall to the maze exit.
Ctrl-C or SIGTERM cancels the active Nav2 goal before exiting.

### Inspect or save the map

```bash
ros2 topic hz /scan
ros2 topic echo /odom --once
ros2 topic echo /map --once --field info
ros2 run nav2_map_server map_saver_cli -f ~/maze_map
```

The map saver writes `~/maze_map.pgm` and `~/maze_map.yaml`.

## 4. Stop or restart

Press **Ctrl-C** in each launch terminal. Stop manual command publishers before
stopping the controller. Restart the maze launch to reset the demonstration.

If ROS 2 cannot find a package, source `~/ros2_ws/install/setup.bash` again.
If Gazebo behaves inconsistently after interrupted experiments, stop old
Gazebo/ROS 2 launches before starting a fresh one.

## Physical robot boundary

The physical LD06 driver is included, but requires a serial device mapping and
on-robot validation. See `src/mini_pupper_4_navigation/README.md`. Physical
navigation additionally needs an external robot base providing odometry/TF,
accepting `/cmd_vel`, and enforcing motor command timeouts.
