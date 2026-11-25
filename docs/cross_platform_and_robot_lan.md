# Cross-platform setup and physical-robot LAN

The workshop has three Dev Containers profiles. Use **Dev Containers: Reopen in
Container** and select the profile for the current task. VS Code shows profiles
from `.devcontainer/devcontainer.json` and its immediate subdirectories.

| Profile | Host | ROS 2 discovery | noVNC |
| --- | --- | --- | --- |
| **Portable Simulation** | Linux, Windows, macOS | Container-local | VS Code forwards 6080/6082 |
| **Linux Robot LAN** | Native Linux Docker | LAN multicast, same domain | Host loopback 6080/6082 |
| **Docker Desktop Robot LAN (Experimental)** | Windows, macOS | CycloneDDS unicast to robot | Host loopback 6080/6082 |

Switching profiles replaces the container named `mp4_ros2_devcontainer`. Your
mounted `src/` changes remain on the host. Rebuild after switching so lifecycle
commands and environment variables match the selected profile.

## Portable simulation

Install VS Code, Dev Containers, and Docker Desktop on Windows/macOS, or Docker
Engine on Linux. Select **Mini Pupper 4 - Portable Simulation**. No X server,
GPU, host networking, or ROS 2 host installation is required.

VS Code forwards `6080` and `6082` to your local browser. If the tabs do not
open, use the **Ports** panel and forward those two TCP ports manually. Do not
publish the unauthenticated noVNC services on a public interface.
`.gitattributes` keeps container shell scripts LF-terminated on Windows
checkouts.

Simulation uses `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`; simulated nodes do
not interfere with physical robots on the workshop LAN.

## Physical robot: common requirements

1. Connect the laptop and robot to the same LAN.
2. Set the same `ROS_DOMAIN_ID` on both. This project defaults to `42`; change it
   if the robot uses another domain.
3. Permit ROS 2/DDS UDP traffic through host and robot firewalls.
4. Keep the robot's ROS 2 base drivers running on the robot. The laptop sends
   and receives ROS 2 topics; it does not need direct access to the robot UART.
5. Confirm the robot IP address and basic network connectivity.

Avoid mixed ROS 2 domains, client-isolated Wi-Fi, VPNs, and guest networks.
Physical-robot motion must be tested in a clear area with the robot initially
supported so its legs cannot drive it off a table.

## Native Linux hardware mode

Select **Mini Pupper 4 - Linux Robot LAN**. This uses native host networking and
ROS 2 subnet discovery. Set the domain before opening the container if needed:

```bash
export ROS_DOMAIN_ID=42
```

Verify discovery from a sourced container terminal:

```bash
source ~/ros2_ws/install/setup.bash
ros2 daemon stop
ros2 node list
ros2 topic list
ros2 topic echo /joint_states --once
ros2 topic echo /scan --once
```

Use the robot's actual topic names if its base configuration differs.

## Windows/macOS hardware mode

Docker Desktop runs Linux containers inside a VM. Its ordinary bridge network
uses NAT, so normal ROS 2 multicast discovery is not a reliable hardware path.
The experimental profile combines Docker Desktop host networking with explicit
CycloneDDS unicast discovery instead of depending on LAN multicast. For a
predictable production/workshop setup on Windows/macOS, use the bridged Linux VM
method below instead.

### 1. Enable Docker Desktop host networking

Docker Desktop **4.34 or later** is required. Sign in, then open **Settings →
Resources → Network → Enable host networking**, and apply/restart. Enhanced
Container Isolation must be disabled. See the
[Docker host-network documentation](https://docs.docker.com/engine/network/drivers/host/).

### 2. Set robot and workstation connection variables

Use numeric LAN IPv4 addresses for the robot and the workstation. `MP4_HOST_IP`
must be the laptop's own address on the robot LAN, not `127.0.0.1`, a Docker
gateway, or `host.docker.internal`. CycloneDDS advertises it as the return
address for robot traffic. This is necessary for NAT traversal but cannot create
missing forwarding/firewall rules, so bidirectional hardware testing remains
mandatory.

macOS/Linux shell:

```bash
export MP4_ROBOT_IP=192.168.1.100  # replace with the robot address
export MP4_HOST_IP=192.168.1.50    # replace with this laptop's LAN address
export ROS_DOMAIN_ID=42
code .
```

Windows PowerShell:

```powershell
$env:MP4_ROBOT_IP = "192.168.1.100"  # replace with the robot address
$env:MP4_HOST_IP = "192.168.1.50"    # replace with this laptop's LAN address
$env:ROS_DOMAIN_ID = "42"
code .
```

Then select **Mini Pupper 4 - Docker Desktop Robot LAN (Experimental)**.
`postStart` writes `~/.ros/mp4-cyclonedds.xml` containing loopback and the robot
as explicit peers plus the workstation's external return address.
The container uses `rmw_cyclonedds_cpp`; DDS interoperability allows it to
communicate with the robot's compatible DDS implementation. The robot needs no
hostname lookup or multicast route to the laptop for initial discovery.

### 3. Verify before commanding motion

```bash
source ~/ros2_ws/install/setup.bash
ros2 daemon stop
ros2 node list
ros2 topic list
ros2 topic echo /joint_states --once
ros2 topic echo /scan --once
ros2 topic info -v /joint_states
printenv RMW_IMPLEMENTATION MP4_ROBOT_IP MP4_HOST_IP CYCLONEDDS_URI ROS_DOMAIN_ID
```

Expected middleware is `rmw_cyclonedds_cpp`. Receiving actual `/joint_states`
and `/scan` samples is required; seeing node names alone does not prove the
return data path works. If no remote nodes or samples appear, check the
robot/laptop IPs and domain, Docker host-network setting, Wi-Fi client
isolation, and firewalls. Restart the container after changing either IP. Do not
launch multiple independent robot commanders simultaneously.

**Hardware validation boundary:** Fast DDS ↔ CycloneDDS communication and
explicit unicast discovery were tested between containers on a Linux bridge.
That does not validate Docker Desktop's NAT/forwarding path or a physical robot.
The Desktop profile remains experimental and must pass live robot tests before
a workshop. Native Linux Robot LAN, either directly or inside a bridged Linux
VM, is the supported fallback if Docker Desktop cannot route DDS discovery
replies or user data correctly.

## Reliable Windows/macOS alternative: bridged Linux VM

Create an Ubuntu 24.04 VM using VirtualBox, VMware, UTM, or another hypervisor.
Set its virtual NIC to **bridged** on the same LAN as the robot. Install Docker
Engine inside that VM, clone/open this repository there, and select **Linux
Robot LAN**. VS Code Remote SSH can be used from the Windows/macOS laptop; ROS 2
still runs entirely inside the container, with no host ROS 2 installation.

This avoids Docker Desktop's DDS address-advertisement/NAT problem. Wi-Fi access
points and hypervisors can still filter multicast, so run the same live topic
tests before allowing the robot to move.

## Connecting directly to an LD06 on the laptop

The normal workshop topology runs the LD06 driver on the robot. A directly
attached USB/UART lidar instead needs OS-specific device passthrough and is not
part of the LAN profile. See `src/mini_pupper_4_navigation/README.md`; direct
serial device paths and permissions remain platform-dependent.
