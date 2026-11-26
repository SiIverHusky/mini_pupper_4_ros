# ROS 2 and noVNC guide

Use this guide to operate the ROS 2 Jazzy workspace, run Mini Pupper 4+
simulations, and control Gazebo and RViz2 through a browser. Use the Stanford
controller only in Gazebo; do not connect it to physical motors.

## 1. Open the workspace

1. Start Docker.
2. Open this repository in VS Code.
3. Run **Dev Containers: Reopen in Container**.
4. Select **Mini Pupper 4 - Portable Simulation**.
5. Wait for the container and workspace builds to finish.
6. Open **Terminal → New Terminal**.

For physical-robot networking, select a robot LAN profile and follow the
[network setup guide](cross_platform_and_robot_lan.md).

### Rebuild after a Dockerfile change

1. Save host-side work and back up any needed files outside `src/` in the
   container.
2. Run **Dev Containers: Rebuild Container**.
3. Select **Rebuild Container Without Cache** if cached layers must also be
   replaced.
4. Wait for `build_ws` to finish before launching ROS 2 nodes.

Do not add a fixed Docker `--name` to a profile. Let Dev Containers create and
track container names.

To remove a legacy fixed-name container, close its VS Code window and run on
the Docker host:

```bash
docker ps -a --filter 'name=^/mp4_ros2_devcontainer$'
docker stop mp4_ros2_devcontainer  # skip if already stopped
docker rm mp4_ros2_devcontainer
```

Stop the previous container before switching profiles. Robot LAN profiles use
fixed host noVNC ports and cannot share them with another running profile.

## 2. Prepare a ROS 2 terminal

Source the base installation and workspace overlay:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
```

Run the second command only after a successful build. Repeat these commands in
new terminals when the shell has not loaded the workspace automatically.

Check the environment:

```bash
printenv ROS_DISTRO ROS_DOMAIN_ID ROS_AUTOMATIC_DISCOVERY_RANGE
ros2 --help
```

For portable simulation, use domain `42` unless the workshop requires another
value. Keep `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` so simulated nodes do not
discover physical robots.

Open separate terminals for each long-running launch, keyboard controller, or
topic publisher. Source the overlay in each terminal.

## 3. Build and test packages

### Build after source edits

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Build one package:

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select mini_pupper_4_control
source install/setup.bash
```

Replace the package name as needed.

### Install dependencies and rebuild

```bash
build_ws
source ~/ros2_ws/install/setup.bash
```

Use this command after changing package dependencies or third-party repository
selections.

### Run tests

```bash
cd ~/ros2_ws
colcon test --packages-select mini_pupper_4_control
colcon test-result --verbose
```

If ROS 2 cannot find a package:

1. Confirm its `package.xml` is under `~/ros2_ws/src/`.
2. Rebuild and check for errors.
3. Source `~/ros2_ws/install/setup.bash` again.
4. Check the package name with `ros2 pkg list`.

## 4. Inspect and operate ROS 2

### Inspect nodes and connections

```bash
ros2 node list
ros2 node info /node_name
ros2 topic list -t
ros2 topic info -v /topic_name
ros2 service list -t
ros2 action list -t
```

Replace placeholder names with names printed by the running system.

Use topics for streams, services for short request/response operations, and
actions for longer operations that provide feedback or need cancellation.

### Read topic data

```bash
ros2 interface show geometry_msgs/msg/Twist
ros2 topic echo /joint_states --once
ros2 topic echo /scan
ros2 topic hz /scan
ros2 topic bw /scan
```

Press **Ctrl-C** to stop a continuous command.

### Publish a topic

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.08}, angular: {z: 0.0}}"
```

Match the YAML fields to the message definition shown by `ros2 interface
show`. Press **Ctrl-C** to stop publishing. Do not run multiple motion
commanders on `/cmd_vel` simultaneously.

### Inspect and change parameters

```bash
ros2 param list /node_name
ros2 param describe /node_name parameter_name
ros2 param get /node_name parameter_name
ros2 param set /node_name parameter_name value
```

Treat `ros2 param set` as a runtime change unless the node provides a separate
way to save the value.

### Call services and actions

Inspect the interface before sending a request:

```bash
ros2 service type /service_name
ros2 interface show service_type
ros2 service call /service_name service_type "{request_field: value}"

ros2 action info /action_name
ros2 action send_goal /action_name action_type "{goal_field: value}"
```

Replace the service or action type and fields with the actual interface.

### Run launch files and executables

```bash
ros2 pkg prefix mini_pupper_4_gazebo
ros2 launch package_name launch_file.py --show-args
ros2 launch package_name launch_file.py argument:=value
ros2 run package_name executable_name
```

Use **Ctrl-C** in the launch terminal to stop the launch and its child nodes.
Stop an old launch before starting another stack that uses the same robot,
Gazebo world, or command topics.

### Record and replay data

```bash
ros2 bag record -a
ros2 bag info rosbag2_YYYY_MM_DD-HH_MM_SS
ros2 bag play rosbag2_YYYY_MM_DD-HH_MM_SS
```

Press **Ctrl-C** to stop recording. Replace the example directory with the
name printed by `ros2 bag record`.

### Refresh command-line discovery

After changing the ROS domain, DDS configuration, or network profile, open a
fresh sourced terminal and run:

```bash
ros2 daemon stop
ros2 node list
```

## 5. Run Mini Pupper simulations

### Visualize the standing model

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_description visualization.launch.py rviz:=true
```

Open RViz2 on port `6082`. Check the model topics if the robot is not visible:

```bash
ros2 topic echo /robot_description --once
ros2 topic echo /joint_states --once
ros2 topic list | grep '^/tf'
```

### Start Gazebo

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_gazebo gazebo.launch.py
```

Open Gazebo on port `6080`. Inspect the model while physics is paused, then
press **Play** when ready.

To start physics immediately and open RViz2:

```bash
ros2 launch mini_pupper_4_gazebo gazebo.launch.py \
  run_immediately:=true rviz:=true
```

Use the Stanford launch below for walking; the basic Gazebo launch does not
start a locomotion controller.

### Start walking

Stop other Gazebo launches, then run:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_control stanford.launch.py rviz:=true
```

Check the controllers in another sourced terminal:

```bash
ros2 control list_controllers
```

Wait until both controllers are active. Start keyboard control:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p speed:=0.08 -p turn:=0.5
```

Click the keyboard tool's terminal before typing. Use the printed keys to move,
Space to stop, and **Ctrl-C** to exit.

Alternatively publish `/cmd_vel` at 10 Hz:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.08}, angular: {z: 0.0}}"
```

Use `linear.x` for forward/backward motion, `linear.y` for lateral motion, and
`angular.z` for yaw. Stay within ±0.2 m/s and ±2 rad/s. Stop the publisher with
**Ctrl-C**. The controller returns to standing after 0.5 seconds without a
command.

### Start the LiDAR maze

Stop manual-control launches and publishers, then run:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_navigation maze.launch.py
```

Check Nav2:

```bash
ros2 lifecycle get /bt_navigator
```

Continue when it reports `active [3]`.

Set a goal in RViz2:

1. Open the RViz2 desktop on port `6082`.
2. Set **Fixed Frame** to `map`.
3. Select **2D Goal Pose**.
4. Click a destination and drag to set its heading.

The robot starts near `(-1.6, -1.6)`. The green exit is near `(1.6, -1.6)`.

To run the guided four-waypoint route instead:

```bash
ros2 run mini_pupper_4_navigation navigate_maze.py
```

Press **Ctrl-C** to cancel the active goal and exit.

Save the map into the mounted workspace:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/maze_map
```

This creates `maze_map.pgm` and `maze_map.yaml` under the host repository's
`src/` directory.

## 6. Connect to noVNC

Use these desktops:

| Application | URL | Display | Browser port | Internal VNC port |
| --- | --- | --- | --- | --- |
| Gazebo | <http://localhost:6080/vnc.html?autoconnect=true&resize=scale> | `:99` | `6080` | `5900` |
| RViz2 | <http://localhost:6082/vnc.html?autoconnect=true&resize=scale> | `:100` | `6082` | `5901` |

Open them in separate tabs. Do not expose these password-free desktops to an
untrusted network.

### Fix local port forwarding

1. Open VS Code's **Ports** panel in the container window.
2. Forward TCP ports `6080` and `6082`.
3. Check the local address assigned to each forward.
4. If VS Code selects another local port, open `/vnc.html` on that local port
   instead of using the default links.
5. Add `?autoconnect=true&resize=scale` to connect automatically and fit the
   desktop to the browser.

### Connect to a remote Linux Docker host

For a robot LAN profile, create an SSH tunnel from the local computer:

```bash
ssh -N \
  -L 6080:127.0.0.1:6080 \
  -L 6082:127.0.0.1:6082 \
  user@remote-host
```

Replace `user@remote-host`, keep the tunnel open, and use the localhost links.
Alternatively forward the ports through VS Code. Do not bind noVNC to a public
interface to bypass tunneling.

### Start and check desktop services

Run in the container:

```bash
start_vnc
printenv DISPLAY RVIZ_DISPLAY NOVNC_PORT RVIZ_NOVNC_PORT
```

Wait for the command to report both desktops ready. It is safe to rerun
`start_vnc`; matching live services are reused.

Inspect logs when startup fails:

```bash
cat ~/.ros/log/websockify.log
cat ~/.ros/log/rviz-websockify.log
cat ~/.ros/log/Xvfb.log
cat ~/.ros/log/rviz-Xvfb.log
cat ~/.ros/log/x11vnc.log
cat ~/.ros/log/rviz-x11vnc.log
```

## 7. Control application windows in noVNC

Click inside a desktop before using its mouse or keyboard controls. Input goes
to the active browser tab.

### Use the noVNC toolbar

1. Click the small arrow or tab at the left edge.
2. Open **Settings** to change scaling and display behavior.
3. Use **Fullscreen** to give the desktop more screen space.
4. Use the clipboard panel for text transfer if the browser permits it.
5. Use the special-keys menu only when an application requires a key sequence
   that the browser intercepts.

The URL option `resize=scale` fits the remote desktop into the browser. It does
not change the remote `1600x900` resolution. Fullscreen and application
maximization are separate controls.

For copying ROS 2 commands, prefer VS Code's integrated terminal over browser
clipboard transfer.

### Manage Openbox windows

| Action | Control |
| --- | --- |
| Focus a window | Click its title bar or interior |
| Move a window | Drag its title bar |
| Resize a window | Drag an edge or corner |
| Maximize or restore | Use the maximize button or double-click the title bar |
| Open the window menu | Right-click the title bar |
| Switch windows | Press Alt-Tab or click another window |
| Close a window | Use its close button or Alt-F4 |
| Open the desktop menu | Right-click empty desktop space |

For a ROS 2 GUI started by a launch file, prefer **Ctrl-C** in the launch
terminal. This stops related nodes together. Do not stop Xvfb, x11vnc, or
websockify just to close an application.

### Open an application on a chosen desktop

Run in a container terminal:

```bash
DISPLAY=:99 xterm       # Gazebo desktop
DISPLAY=:100 xterm      # RViz2 desktop
```

Gazebo and RViz2 use different displays, so their windows cannot be dragged
between browser tabs. Use the launch argument `rviz_display` only with a
display that has already been started.

### Navigate RViz2 and Gazebo

In RViz2:

- Use the view mouse controls and wheel to orbit, pan, and zoom.
- Use **Fixed Frame = map** for the maze.
- Use **2D Goal Pose** to click-drag a Nav2 destination.
- Check the **Displays** panel if the map, scan, TF, or model is hidden.

In Gazebo:

- Use the scene mouse controls to move the camera.
- Use the toolbar to select models and start or pause physics.
- Use ROS 2 `/cmd_vel` commands for locomotion; moving the camera does not move
  the robot.

## 8. Connect to a physical robot

1. Follow the [network setup guide](cross_platform_and_robot_lan.md).
2. Match the robot and workstation `ROS_DOMAIN_ID`.
3. Start the robot's own base and sensor drivers.
4. Verify incoming data before sending any command:

   ```bash
   source ~/ros2_ws/install/setup.bash
   ros2 daemon stop
   ros2 node list
   ros2 topic list
   ros2 topic echo /joint_states --once
   ros2 topic echo /scan --once
   ```

5. Use the robot's actual topic names if they differ.
6. Support the robot and clear the surrounding area before motion tests.
7. Run only one motion commander.

Do not treat a node name as proof of bidirectional communication; receive real
topic samples. Physical navigation requires a base that publishes odometry and
TF, accepts `/cmd_vel`, and stops motors when commands expire. Do not use the
Gazebo Stanford launch as a hardware driver.

## 9. Troubleshoot common failures

### Docker reports a container-name conflict

1. Remove fixed `--name` arguments from every Dev Containers profile.
2. Close VS Code windows attached to old containers.
3. Inspect the old container with `docker ps -a`.
4. Stop and remove only the obsolete project container after backing up
   unmounted files.
5. Reopen or rebuild through Dev Containers.

### noVNC refuses the connection

1. Run `start_vnc` and fix any reported error.
2. Check websockify logs.
3. Check VS Code's **Ports** panel and use the displayed local addresses.
4. Check whether another local process uses `6080` or `6082`.
5. For a remote LAN profile, use SSH or VS Code forwarding instead of a public
   host address.

### The desktop is blank or the application is in the wrong tab

1. Run `start_vnc`.
2. Check Xvfb, Openbox, x11vnc, and websockify logs under `~/.ros/log/`.
3. Use `DISPLAY=:99` for Gazebo and `DISPLAY=:100` for RViz2.
4. Stop stale simulation launches.
5. Refresh the browser after services and applications are running.

### Keyboard control does nothing

1. Click the terminal running `teleop_twist_keyboard`, not noVNC.
2. Confirm both ROS 2 controllers are active.
3. Stop duplicate `/cmd_vel` publishers.
4. Check command and joint-state data:

   ```bash
   ros2 topic echo /cmd_vel --once
   ros2 topic echo /joint_states --once
   ros2 control list_controllers
   ```

### ROS 2 nodes do not discover each other

1. Use terminals in the intended container and source the same overlay.
2. Check `ROS_DOMAIN_ID` and `ROS_AUTOMATIC_DISCOVERY_RANGE`.
3. Keep portable simulation at `LOCALHOST`; use a robot LAN profile for
   physical robots.
4. Run `ros2 daemon stop` and retry from a fresh terminal.
5. For hardware, check IP addresses, firewalls, LAN isolation, and incoming
   topic samples.

### The simulated robot stands still

1. Use `stanford.launch.py` or `maze.launch.py`, not the visualization-only
   Gazebo launch.
2. Unpause physics.
3. Confirm both controllers are active.
4. Publish repeatedly, such as with `-r 10`.
5. Confirm the message type is `geometry_msgs/msg/Twist` and stop competing
   commanders.
