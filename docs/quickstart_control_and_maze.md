# Control Mini Pupper 4+ and solve the maze

Follow these steps to drive the robot in Gazebo with a keyboard or ROS 2 topic,
then navigate the LiDAR maze. Do not use this controller to drive physical
motors.

## 1. Open the environment

1. Open the repository in VS Code.
2. Run **Dev Containers: Reopen in Container**.
3. Select **Mini Pupper 4 - Portable Simulation**.
4. Wait for the build to finish.
5. Open a container terminal and source the workspace:

   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/ros2_ws/install/setup.bash
   ```

If the second `source` command fails, build the workspace:

```bash
build_ws
source ~/ros2_ws/install/setup.bash
```

Open both browser desktops:

| Desktop | URL |
| --- | --- |
| Gazebo | <http://localhost:6080/vnc.html?autoconnect=true&resize=scale> |
| RViz2 | <http://localhost:6082/vnc.html?autoconnect=true&resize=scale> |

If a page does not load, forward its TCP port in VS Code's **Ports** panel.
Use `6080` for Gazebo and `6082` for RViz2.

## 2. Start walking

Stop other Gazebo launches with **Ctrl-C**. Then start the Stanford controller:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_control stanford.launch.py rviz:=true
```

Wait for Gazebo to open and the controllers to activate. In a second sourced
terminal, check:

```bash
ros2 control list_controllers
```

Confirm that `joint_state_broadcaster` and `joint_trajectory_controller` are
`active`.

## 3. Drive the robot

Choose one control method. Do not run both at the same time.

### Option A: keyboard

Open a second container terminal and run:

```bash
source ~/ros2_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p speed:=0.08 -p turn:=0.5
```

Click the terminal to give it keyboard focus. Use the keys printed by the
program:

| Key | Action |
| --- | --- |
| `i` / `,` | Forward / backward |
| `j` / `l` | Rotate left / right |
| Shift + movement key | Lateral movement |
| Space | Stop |
| `q` / `z` | Adjust maximum speed |
| Ctrl-C | Exit |

Do not type these keys into the noVNC window; the keyboard tool reads its own
terminal.

### Option B: ROS 2 topic

Open a second sourced terminal. Publish forward motion:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.08}, angular: {z: 0.0}}"
```

Try other motions by changing these fields:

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

Press **Ctrl-C** to stop a repeating publisher. Keep publishing at least every
0.5 seconds for continuous motion. After commands stop, the controller returns
to its standing pose.

## 4. Check motion problems

Run these checks in another sourced terminal:

```bash
ros2 topic echo /cmd_vel --once
ros2 topic echo /joint_states --once
ros2 control list_controllers
```

If the robot does not move:

1. Confirm Gazebo is running and physics is not paused.
2. Confirm both controllers are active.
3. Confirm only one `/cmd_vel` publisher is running.
4. Confirm the publisher uses `geometry_msgs/msg/Twist`.
5. Stop duplicate Gazebo or controller launches before retrying.

## 5. Start the LiDAR maze

Stop the walking launch and all manual command publishers. Start the maze:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_navigation maze.launch.py
```

Wait for Gazebo and RViz2 to open. Check Nav2 in another sourced terminal:

```bash
ros2 lifecycle get /bt_navigator
```

Continue when the result is `active [3]`.

Use the Gazebo tab for the 3D view. Use the RViz2 tab for the map, laser scan,
costmaps, and planned path.

## 6. Navigate to the exit

Choose one method.

### Option A: set a goal in RViz2

1. Open the RViz2 desktop on port `6082`.
2. Set **Fixed Frame** to `map` if it is not already selected.
3. Select **2D Goal Pose** in the toolbar.
4. Click the destination on the map.
5. Drag in the desired final heading and release.
6. Watch the path and robot motion.

The robot starts near `(-1.6, -1.6)`. The green exit marker is near
`(1.6, -1.6)`.

### Option B: run the guided route

After Nav2 becomes active, run in another sourced terminal:

```bash
ros2 run mini_pupper_4_navigation navigate_maze.py
```

The route follows four waypoints around the central wall. Press **Ctrl-C** to
cancel the active goal and exit.

## 7. Inspect and save the map

Check sensor and map data:

```bash
ros2 topic hz /scan
ros2 topic echo /odom --once
ros2 topic echo /map --once --field info
```

Save the map:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/maze_map
```

This writes `maze_map.pgm` and `maze_map.yaml` into the mounted `src/`
directory. Move them into a package or another project directory before
committing them.

## 8. Stop cleanly

1. Stop keyboard or topic command publishers with **Ctrl-C**.
2. Stop the guided route with **Ctrl-C** if it is running.
3. Stop each ROS 2 launch with **Ctrl-C**.
4. Wait for Gazebo and RViz2 processes to exit before starting another stack.

For physical LiDAR or robot networking, follow the
[navigation package guide](../src/mini_pupper_4_navigation/README.md) and
[network setup guide](cross_platform_and_robot_lan.md).
