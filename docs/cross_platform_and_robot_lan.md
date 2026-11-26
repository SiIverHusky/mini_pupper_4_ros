# Connect ROS 2 across hosts and to a physical robot

Choose the profile for the task:

| Task | Host | Profile | ROS discovery |
| --- | --- | --- | --- |
| Gazebo simulation only | Any supported host | **Mini Pupper 4 - Portable Simulation** | `LOCALHOST` |
| Physical robot, native Docker | Linux | **Mini Pupper 4 - Linux Robot LAN** | `SUBNET`, host network |
| Physical robot, Windows or macOS | Windows or macOS | **Mini Pupper 4 - Docker Desktop Robot LAN (Experimental)** | `SYSTEM_DEFAULT`, static Cyclone DDS peer |

Use separate hosts for independent ROS 2 deployments. Do not use the physical
Stanford controller as a hardware driver.

## 1. Prepare Docker and VS Code

Install:

- Git;
- Docker Engine or Docker Desktop;
- VS Code;
- Dev Containers extension `ms-vscode-remote.remote-containers`.

On Linux, enable rootless Docker access or add the user to the `docker` group:

```bash
sudo usermod -aG docker "$USER"
```

Log out and back in, then check:

```bash
docker run --rm hello-world
```

Open the repository in VS Code before selecting a profile.

## 2. Use portable simulation

1. Run **Dev Containers: Reopen in Container**.
2. Select **Mini Pupper 4 - Portable Simulation**.
3. Open a container terminal.
4. Source and check the workspace:

   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/ros2_ws/install/setup.bash
   ros2 pkg list | grep '^mini_pupper_4'
   ```

5. Start Gazebo:

   ```bash
   ros2 launch mini_pupper_4_gazebo gazebo.launch.py
   ```

6. Start walking when Gazebo is ready:

   ```bash
   ros2 launch mini_pupper_4_control stanford.launch.py rviz:=true
   ```

Open [Gazebo](http://localhost:6080/vnc.html?autoconnect=true&resize=scale) and
[RViz2](http://localhost:6082/vnc.html?autoconnect=true&resize=scale).
Forward ports `6080` and `6082` in VS Code if necessary.

This profile keeps DDS traffic inside the container. Use it to prevent a
simulation from discovering physical robots.

## 3. Configure ROS networking

All profiles default to `ROS_DISTRO=jazzy` and `ROS_DOMAIN_ID=42`. Discovery
depends on the profile:

- Portable Simulation uses `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.
- Linux Robot LAN uses `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`.
- Docker Desktop Robot LAN uses `SYSTEM_DEFAULT` and generated Cyclone DDS
  static-peer configuration.

Set a different domain in the host terminal before reopening the folder:

```bash
export ROS_DOMAIN_ID=7
```

On Windows PowerShell:

```powershell
$env:ROS_DOMAIN_ID = "7"
```

Use the same domain on the robot and workstation. Source the workspace after
opening the container.

### Portable simulation networking

Keep `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` for DDS isolation. This prevents
the simulation from discovering physical robots through DDS.

### Physical robot networking

Connect the robot and workstation to the same LAN. Start with a switched LAN
rather than a guest Wi-Fi network with client isolation. Use DHCP unless a
static address plan is required.

Record interface and address details:

```bash
ip -brief address
ip route
```

Use the Linux profile on native Linux. Use the Desktop profile only with
Docker Desktop host networking enabled and valid static peer addresses.

## 4. Start a Linux robot container

Use native Linux for direct robot networking and USB device access.

1. Select **Mini Pupper 4 - Linux Robot LAN**.
2. Connect the robot and workstation to the same LAN.
3. Check network connectivity:

   ```bash
   ping -c 4 <robot-ip>
   printenv ROS_DOMAIN_ID ROS_AUTOMATIC_DISCOVERY_RANGE
   ```

4. Source the workspace:

   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/ros2_ws/install/setup.bash
   ```

This profile uses `--network=host` and `--ipc=host`. It does not map serial
devices automatically. Add an explicit `--device` entry for a directly attached
LiDAR, as shown in section 8. The container and robot must use the same domain
and compatible ROS interfaces.

## 5. Start a Windows or macOS robot container

1. Enable Docker Desktop host networking. This profile is experimental and
   requires that feature.
2. Identify the robot's reachable IPv4 address and the workstation's reachable
   LAN IPv4 address.
3. Set both addresses in the host environment before opening VS Code.

   Windows PowerShell:

   ```powershell
   $env:MP4_ROBOT_IP = "192.168.1.50"
   $env:MP4_HOST_IP = "192.168.1.20"
   ```

   macOS terminal:

   ```bash
   export MP4_ROBOT_IP=192.168.1.50
   export MP4_HOST_IP=192.168.1.20
   ```

   Replace both example addresses with actual values.

4. Start VS Code from that environment so it inherits the variables.
5. Select **Mini Pupper 4 - Docker Desktop Robot LAN (Experimental)**.
6. Rebuild after changing either address.

The profile requires both variables. Its startup command validates the IPv4
addresses and writes `~/.ros/mp4-cyclonedds.xml`. The generated configuration:

- selects Cyclone DDS through `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`;
- disables multicast;
- sets the external address to `MP4_HOST_IP`;
- adds loopback and `MP4_ROBOT_IP` as peers.

Inspect the active settings inside the container:

```bash
printenv MP4_ROBOT_IP MP4_HOST_IP RMW_IMPLEMENTATION CYCLONEDDS_URI
ros2 doctor --report
```

Open [Gazebo](http://localhost:6080/vnc.html?autoconnect=true&resize=scale)
and [RViz2](http://localhost:6082/vnc.html?autoconnect=true&resize=scale). If
Docker Desktop does not expose those host-network ports, forward TCP `6080`
and `6082` manually in VS Code's **Ports** panel and use its assigned local
URLs.

Keep ROS 2 nodes that need physical serial devices on the robot or a Linux
host. Run visualization and higher-level control in the Desktop container,
then test every physical interface before moving the robot.

## 6. Reopen, rebuild, and switch profiles

To reopen an existing container, run **Dev Containers: Reopen in Container**.

After editing the Dockerfile or switching profiles:

1. Save host-side work and back up needed unmounted container files.
2. Run **Dev Containers: Rebuild Container**.
3. Use **Rebuild Container Without Cache** when cached layers must be replaced.
4. Wait for `build_ws` to complete.

Do not set a fixed Docker `--name`. Dev Containers creates and tracks names
automatically.

To clean up a legacy fixed-name container, run on the Docker host after
closing its VS Code window:

```bash
docker ps -a --filter 'name=^/mp4_ros2_devcontainer$'
docker stop mp4_ros2_devcontainer  # skip if already stopped
docker rm mp4_ros2_devcontainer
```

These commands remove the container and its unmounted files. The host `src/`
bind mount is not removed.

Stop the previous container before switching profiles. Robot LAN profiles use
fixed host noVNC ports and cannot share them with another running profile.

## 7. Verify ROS 2 communication

Source both terminals, then run on the container:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 daemon stop
ros2 node list
ros2 topic list
```

On the robot, use its supplied drivers and matching ROS domain. Then check
incoming data on the workstation:

```bash
ros2 topic echo /joint_states --once
ros2 topic echo /scan --once
```

Use the robot's actual topic names if they differ. Do not treat a node list as
proof that both directions work; receive topic samples before continuing.

For a controlled discovery test, run on one host:

```bash
ros2 topic pub /workshop_test std_msgs/msg/String "{data: hello}"
```

Run on the other host:

```bash
ros2 topic echo /workshop_test
```

Stop the publisher with **Ctrl-C**.

## 8. Connect a physical LD06 LiDAR

Inspect available serial devices on the Linux host:

```bash
ls -l /dev/ttyUSB* /dev/ttyAMA* 2>/dev/null
```

Select the LiDAR device explicitly. Common paths are `/dev/ttyUSB0` for a USB
adapter and `/dev/ttyAMA2` for the robot's serial port. Do not guess from
another device that happens to be present.

The LD06 runs at **230400 baud**. Inspect the device owner and group:

```bash
stat -c '%A %U %G %n' /dev/ttyUSB0
```

For a persistent installation, assign the device to an appropriate group with
a udev rule and add the user to that group. For a temporary user-only ACL,
use:

```bash
sudo setfacl -m u:"$USER":rw /dev/ttyUSB0
```

The ACL may disappear after reconnecting the device or rebooting. Do not make
the device writable by every user.

The portable simulation profile does not map serial devices. For a directly
attached LiDAR in the Linux Robot LAN profile, add this entry to the existing
`runArgs` array in `.devcontainer/linux-robot/devcontainer.json`:

```json
"--device=/dev/ttyUSB0:/dev/ttyUSB0"
```

Keep the existing network and IPC entries, then rebuild the container. Do not
add a device mapping unless the physical device is attached to that Linux
host.

Then launch the workshop driver:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_navigation lidar.launch.py port:=/dev/ttyUSB0
```

The launch file sets the baud rate to `230400` and publishes `/scan` in
`lidar_link`. Inspect its arguments if needed:

```bash
ros2 launch mini_pupper_4_navigation lidar.launch.py --show-args
```

Check scan data:

```bash
ros2 topic echo /scan --once
```

For simulated LiDAR, use the Gazebo `/scan` topic and do not start a physical
serial driver in the same workflow.

## 9. Operate noVNC remotely

For a robot LAN profile, tunnel noVNC through SSH from the workstation:

```bash
ssh -N \
  -L 6080:127.0.0.1:6080 \
  -L 6082:127.0.0.1:6082 \
  user@remote-host
```

Keep the tunnel open. Then use:

- <http://localhost:6080/vnc.html?autoconnect=true&resize=scale>;
- <http://localhost:6082/vnc.html?autoconnect=true&resize=scale>.

Alternatively use VS Code's **Ports** panel to forward TCP `6080` and `6082`.
Use the displayed local addresses if VS Code assigns different local ports.

The desktops have no VNC password. Do not expose their host ports on untrusted
networks. Run `start_vnc` inside the container if either desktop is missing.

## 10. Prepare for physical motion

Before enabling a motor command:

1. Receive `/joint_states`, `/odom`, and TF from the actual base.
2. Confirm the base accepts `geometry_msgs/msg/Twist` on the expected
   `/cmd_vel` topic.
3. Confirm the motor driver stops when commands expire.
4. Support the robot, clear the area, and establish a physical stop method.
5. Run only one motion commander.

A Collision Monitor can limit commands from configured sources. It does not
stop a driver subscribed directly to raw `/cmd_vel` and is not an emergency
stop.

## 11. Troubleshoot the connection

| Symptom | Action |
| --- | --- |
| Container-name conflict | Remove fixed `--name`; stop and remove only the obsolete project container after backup. |
| Build stops at ROS packages | Run `rosdep update`, then `build_ws` and inspect package errors. |
| Package not found | Rebuild, source `~/ros2_ws/install/setup.bash`, and run `ros2 pkg list`. |
| Remote `localhost` fails | Use VS Code forwarding or an SSH tunnel. |
| Nodes missing | Check domain, discovery range, LAN, firewall, and interface selection. |
| `/scan` absent | Check the serial device, permissions, driver arguments, and robot power. |
| Robot does not move | Check `/cmd_vel`, odometry, TF, motor timeout, and that only one commander is active. |
| noVNC missing | Run `start_vnc`, check `~/.ros/log/`, and verify ports. |
| Cannot switch networks | Close the previous VS Code container window before starting another profile. |

For ROS 2 commands and window controls, follow the
[ROS 2 and noVNC guide](ros2_and_novnc_guide.md).
