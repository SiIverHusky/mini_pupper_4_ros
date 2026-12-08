# mini_pupper_4_bringup

Use this package to assemble the Mini Pupper 4 SKU2's autonomy stack one layer
at a time, in the MuJoCo maze or on the robot. Each layer has its own launch
file, and `check` tells you whether a layer is up before you start the next:

| Layer | Launch file | What it does |
| --- | --- | --- |
| 1 | `sim.launch.py` or `robot.launch.py` | The simulator or the robot's driver and LiDAR: joint angles, IMU, `scan_raw`, joint targets in. |
| 2 | `description.launch.py` | `robot_state_publisher`: the frames of every body part, the LiDAR and the IMU. |
| 3 | `perception.launch.py` | The scan leveller: `scan_raw` to `scan`, without floor hits when the body tilts. |
| 4 | `locomotion.launch.py` | The gait: `/cmd_vel` to joint targets. `gait:=rl` (the RL walker, which also gets up) or `gait:=classic` (the Stanford trot). |
| 5 | `odometry.launch.py` | Leg odometry and the gyro in an EKF: `/odom` and `odom -> base_link`. |
| 6 | `slam.launch.py` | SLAM Toolbox: the map and `map -> odom`, with settings for narrow passages. |
| 7 | `navigation.launch.py` | Nav2, with the parameters file of the gait (in simulation or on the robot). |
| | `rviz.launch.py` | RViz2 with the robot, the scan, the map and the plan. |

`stack.launch.py` starts every layer from one file. `starter.launch.py` is the
same file with only RViz2 and the simulator filled in, to complete yourself.

## Prerequisites

Install the Python packages listed in the
[mini_pupper_4_mujoco README](../mini_pupper_4_mujoco/README.md#prerequisites).
The odometry layer needs `robot_localization`:

```bash
sudo apt install ros-jazzy-robot-localization
```

Build and source the workspace:

```bash
build_ws
source ~/ros2_ws/install/setup.bash
```

## Choose simulation or the robot

Every layer reads `MP4_MODE` from the environment:

- `MP4_MODE=sim` (the default): every node uses the simulator's clock.
- `MP4_MODE=robot`: every node uses the wall clock.

Set it in every terminal, for example `export MP4_MODE=sim`.

## Assemble the stack in simulation

Start each layer in its own sourced terminal, in order, and check it from
another one before going on:

```bash
ros2 launch mini_pupper_4_bringup rviz.launch.py            # optional, first: watch each layer appear
ros2 launch mini_pupper_4_bringup sim.launch.py spawn:=left_top
ros2 run mini_pupper_4_bringup check sim
ros2 launch mini_pupper_4_bringup description.launch.py
ros2 run mini_pupper_4_bringup check description
ros2 launch mini_pupper_4_bringup perception.launch.py
ros2 run mini_pupper_4_bringup check perception
ros2 launch mini_pupper_4_bringup locomotion.launch.py gait:=rl
ros2 run mini_pupper_4_bringup check locomotion
ros2 launch mini_pupper_4_bringup odometry.launch.py gait:=rl spawn:=left_top
ros2 run mini_pupper_4_bringup check odometry
ros2 launch mini_pupper_4_bringup slam.launch.py gait:=rl
ros2 run mini_pupper_4_bringup check slam
ros2 launch mini_pupper_4_bringup navigation.launch.py gait:=rl
ros2 run mini_pupper_4_bringup check navigation
```

Give the odometry, SLAM and navigation layers the same `gait` as the
locomotion layer, and the odometry layer the same `spawn` as the simulator: in
simulation the EKF starts at the spawn pose, so the map lines up with the
maze. Nav2 needs about 20 seconds to become active.

Then send a goal with RViz2's **2D Goal Pose** button, or from a terminal:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 0.55, y: -0.10}, orientation: {w: 1.0}}}}"
```

`(0.55, -0.10)` is on the goal platform. `course_run` in `mini_pupper_4_mujoco`
sends the same goal and scores the run against the simulator's true pose.

The same stack from one file:

```bash
ros2 launch mini_pupper_4_bringup stack.launch.py gait:=rl spawn:=left_top
```

`stack.launch.py` takes `gait`, `spawn`, `rviz` (default `true`), `nav_params`
(a Nav2 parameters file of your own), `stall` (below), the RL walker's
`turn_wz` (default 1.0 rad/s), `turn_creep`, `vx_max`, `burst_vx` and
`climb_vx` (see the [RL walker's README](../mini_pupper_4_rl_walker/README.md)),
and on the robot `policies`, `scale`, `port`, `lidar`, `servo_mode` and
`estop_file`.

In simulation the navigation layer uses the robot's settings for the RL walker
(`mini_pupper_4_mujoco`'s `config/nav2_rl_walker.yaml`, at 0.12 m/s) and SLAM
uses this package's `config/slam_robot.yaml`, as on the robot.

`sim.launch.py` and `odometry.launch.py` also take `layout:=` for the flat
layouts of walls in `mini_pupper_4_mujoco` (give both the same `layout` and
`spawn`).

## Check a layer

```bash
ros2 run mini_pupper_4_bringup check <layer>
```

`<layer>` is `sim`, `robot`, `description`, `perception`, `locomotion`,
`odometry`, `slam` or `navigation`. Each check listens for 3 seconds once
messages arrive, prints `PASS` or `FAIL` per item with a hint, and exits with
`0` when everything passes. Nothing is moved.

| Layer | Passes when |
| --- | --- |
| `sim` | `/clock` at 100 Hz, `/joint_states` at 150 Hz, `/imu/data` at 80 Hz, `/scan_raw` at 8 Hz or more. |
| `robot` | `/joint_states`, `/imu/data` and `/scan_raw` at those rates. |
| `description` | The frames `base_link -> lidar_link` and `base_link -> imu_link` exist. |
| `perception` | `/scan` at 8 Hz or more. |
| `locomotion` | Joint targets at 20 Hz or more. |
| `odometry` | `/odom` at 30 Hz or more and the frame `odom -> base_link`. |
| `slam` | The frame `map -> odom` and a map on `/map`. |
| `navigation` | `controller_server`, `planner_server`, `bt_navigator`, `velocity_smoother` and `collision_monitor` active. |

## Understand the odometry layer

The gaits are open loop: they step at the speed they are commanded. The
`odometry` node estimates the robot's speed from the command the gait
executes, clipped and timed out as the gait does, times a scale measured for
each gait (achieved over commanded speed on a flat floor in simulation: 0.95
for `rl`, 0.93 for `classic`). Pass `scale:=` for your robot's own value. With
the RL walker the speed is zero unless `/locomotion/state` is `walking`.

| Topic | Type | Direction | Notes |
| --- | --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | subscribed | The gait's command. |
| `/imu/data` | `sensor_msgs/Imu` | subscribed | Gyro and orientation. |
| `/locomotion/state` | `std_msgs/String` | subscribed | From the RL walker. |
| `/odom/raw` | `nav_msgs/Odometry` | published | 50 Hz, forward and sideways speed only. |
| `/imu/gyro` | `sensor_msgs/Imu` | published | The turn rate about the vertical, from the gyro and the IMU's orientation: right at any tilt, also while the robot gets up. |

The EKF (`robot_localization`, `config/ekf.yaml`) fuses the two in 2D: the
speeds from `/odom/raw` and the yaw rate from `/imu/gyro`, never an absolute
heading. It publishes `/odom` and `odom -> base_link`. SLAM then corrects the
drift on the map.

Because the odometry counts the commanded walk, a walker that walks in place
(at a step it cannot climb, or against a wall) still looks as if it moves.
`stall:=log` or `stall:=on` adds a stall watch (`stall_watch.py`): when the
LiDAR's range straight ahead (`/scan_raw`) stays within 3 cm for 5 s while a
forward walk is commanded, and 3 s more, the node logs a stall and publishes
`true` on `/stall` (`false` when it clears). With `on` the forward speed also
counts as zero while stalled, so Nav2's progress check fails and its recovery
runs. The default is `off`; the robot start uses `log`.

## Run on the robot

On the robot's Raspberry Pi, with `MP4_MODE=robot`, the first layer is
`robot.launch.py`: the driver from `mini_pupper_4_driver` and the LD06 LiDAR
on `scan_raw`. It starts publish-only, so nothing moves:

```bash
export MP4_MODE=robot
ros2 launch mini_pupper_4_bringup robot.launch.py
ros2 run mini_pupper_4_bringup check robot
```

| Argument | Default | Use |
| --- | --- | --- |
| `publish_only` | `true` | `false`: the driver arms at once and the legs follow the locomotion layer. |
| `arm_on_request` | `false` | `true`: publish-only until `ros2 service call /mp4_driver/arm std_srvs/srv/Trigger`. |
| `policies` | empty | This robot's policy export (`walker/`, `getup/`, each with the robot's calibration file); empty: the packaged policies. Give the locomotion layer the same folder. |
| `rt_priority` | `50` | The driver's real-time priority; `0`: none. |
| `servo_mode` | `pwm` | `pwm`: the gains the policies were identified with; `current`: the servo boards' current loop. |
| `estop_file` | empty | A path: the driver goes limp as soon as that file exists (an e-stop that needs no ROS discovery). |
| `getup` | `off` | `auto`: the get-up, if the firmware has its mode. Keep it off until walking works. |
| `port`, `lidar_port`, `lidar` | `/dev/ttyAMA0`, `/dev/ttyAMA2`, `true` | The serial ports, and whether to start the LiDAR. |

Once armed, the driver ramps the legs to the stand, and turns the servos off
again after 10 s without joint targets. To turn the servos off at once:

```bash
ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"
```

Read the [driver's README](../mini_pupper_4_driver/README.md) first. The other
layers are the same as in simulation, with these differences:

- The EKF starts at zero.
- The scan leveller resamples every scan to 500 beams: the LD06 returns
  500-504 beams a turn, and SLAM Toolbox drops scans whose count differs from
  its first.
- The RL walker runs at real-time priority 40 and sends every turn on the spot
  at least 1.0 rad/s (`turn_wz`): on the robot a slower turn right after
  walking often does not start.
- The navigation layer uses this package's `config/nav2_rl_robot.yaml` or
  `config/nav2_classic_robot.yaml`: the simulation's settings with a 0.5 s scan
  timeout in the collision monitor and a 500 ms server timeout in the behaviour
  tree (at 20 ms the busy Pi missed it and every recovery failed at once); the
  RL walker's file walks at 0.10 m/s. `config/nav2_rl_robot_fast.yaml` walks at
  0.12 m/s, and `config/nav2_rl_robot_slopes.yaml` is for a course with slopes:
  it never turns on the spot.

The RL walker's Nav2 files, in simulation and on the robot, act on a stalled
robot quickly:

- the progress check is `MapProgressChecker` from
  [`mini_pupper_4_nav_plugins`](../mini_pupper_4_nav_plugins/README.md): no
  progress of 0.10 m in 8 s on SLAM's map pose, which a walk in place does not
  move, starts the recoveries;
- the behaviour tree `navigate_to_pose_fast.xml` (in `mini_pupper_4_mujoco`)
  runs them without waiting: a short back-up or clearing the costmaps;
- the back-up checks its own footprint, the body inset 1-2 cm, published by
  the `behavior_footprint` node, which the navigation layer starts when the
  file asks for it. With the padded footprint a wall beside the robot refused
  every back-up. While the robot is on, or was just on, stairs or a slope, the
  node refuses every back-up: the costmaps cannot see a drop behind the robot;
- the costmaps read `/scan_costmap`, the level scans only (from the scan
  leveller): tilted on stairs, scans drew walls that were not there.

`stack.launch.py` with `MP4_MODE=robot` starts the robot layer with
`arm_on_request:=true`: every layer comes up with the legs idle, and the legs
arm only when you call `/mp4_driver/arm`.

## Start the robot with one command

`scripts/` holds a start for the robot that runs every check before the legs
move. Install the workspace on the Pi once, from a clone of this repository,
then log out and in:

```bash
DOMAIN=21 bash src/mini_pupper_4_bringup/scripts/install_robot.sh
```

`install_robot.sh` installs ROS 2 packages, MuJoCo and the `mp4-sim` and `mp4-rl`
Python packages (without PyTorch) and the bridge for the laptop link (below),
builds the workspace in `~/ros2_ws`, gives your user a real-time priority limit,
turns Ubuntu's automatic updates off (an upgrade during a walk can starve the
driver; `KEEP_UPDATES=1` leaves them on) and saves the robot's ROS domain in
`~/.mp4_env`. Give each robot its own domain.

Calibrate once per robot before its first start, and again after a servo is
recalibrated or a leg remounted. Each robot's servo offsets are stored on its
servo board, and the driver refuses to arm policies made for offsets more than
1 deg away. `calibrate_robot.sh` reads the offsets (the legs move: they go limp
during the read and the board stands the robot up about 2 s after it, so keep
hands clear), exports the released walker and get-up again for them, checks
each joint's range against the trained one (PASS, WARN or FAIL in `report.md`)
and writes the result to `~/.config/mini_pupper_4/policies/`, which the start
then uses:

```bash
source ~/ros2_ws/install/setup.bash
S=$(ros2 pkg prefix mini_pupper_4_bringup)/share/mini_pupper_4_bringup/scripts
bash $S/calibrate_robot.sh
```

Put the robot on the floor, then, inside `tmux` on the Pi:

```bash
source ~/ros2_ws/install/setup.bash
S=$(ros2 pkg prefix mini_pupper_4_bringup)/share/mini_pupper_4_bringup/scripts
bash $S/start_robot.sh                            # goals typed in, or clicked in RViz2
GOALS="0.5,0 0.5,0.5,90" bash $S/start_robot.sh   # goals x,y[,heading deg] in turn
```

The start:

1. refuses an unset ROS domain, a running `mp4-robot` service, a servo or
   LiDAR port that something else holds, and a locomotion node that is
   already running (`pi-announce`, which shows the Pi's address on the
   robot's screen, may run: it lets go of the port);
2. starts `stack.launch.py` with this robot's calibrated policies (or
   `POLICIES=folder`; `POLICIES=` for the packaged ones) and the legs idle
   (the servo board holds the stand), records a `ros2 bag`, starts the laptop
   link (below) and waits for the driver's report and for Nav2. It stops
   if the driver would refuse to arm (for example offsets that differ from the
   policies' calibration: run `calibrate_robot.sh`) or if the driver or the
   walker has no real-time priority;
3. asks for one Enter ("hands off"), arms the legs and checks that the driver
   streams;
4. sends each goal in the map's frame, which starts at the robot's start pose
   (x ahead, y to the left, metres), with a 180 s timeout, and checks the driver
   after each. A goal that Nav2 has not started within 20 s (`ACCEPT_S`) is
   sent once more, and so is a goal Nav2 reports reached while SLAM puts the
   robot more than 0.15 m from it (`RESEND_M`): Nav2 judges arrival on the
   odometry, which counts a walk in place;
5. at the end stops the driver gracefully and saves the map.

Ctrl-C cancels the goal and turns the servos off; the robot then stays limp
until you press Enter (at most 10 min), and the servo board stands it up about
2 s later. The start's e-stop is a file the driver watches (`estop_file`), so
it needs no ROS discovery; if the driver does not confirm it in its log within
2 s, the start sends `/estop` as well, and if that is not confirmed either, it
stops everything at once and the board stands the robot up about 2 s later:
hold the robot. A second Ctrl-C stops everything at once. Keep
an e-stop open in a second terminal (every Enter turns the servos off), and
use `cancel_goal.sh` to give up one goal without ending the start:

```bash
python3 $S/estop.py
bash $S/cancel_goal.sh
```

The logs of each start, the bag, the goals' results and the map are in
`~/mp4_runs/start_<date>_<time>/`. The start's settings are environment
variables, listed at the top of `start_robot.sh`: for example `NAV=slopes` for
a course with slopes or `NAV=fast`, `SCALE` for the robot's odometry scale,
`SERVO_MODE` (default `current`, the servo board's walking preset; `pwm` for the
gains the policies were identified with), `STALL` (default `log`), `VX_MAX`,
`BURST_VX`, `CLIMB_VX`, `TURN_WZ`. The bag also records `/stall` and the global
costmap.

`turn_test.py` checks the turns on the spot of an armed robot without Nav2:
run it in another terminal while the start waits for a goal, with
`TURN_WZ=0` given to the start so the rates are as sent:

```bash
python3 $S/turn_test.py turns.json after_walk
```

### Watch and drive it from a laptop

The start also runs a bridge (`zenoh-bridge-ros2dds`) that laptops connect to on
TCP port 7447 (`LINK=0` turns it off). In the workshop image, with no simulation
running in the container (its commands would reach the robot: `robot_link`
refuses), while the robot's start is running:

```bash
robot_link <IP>                 # the robot's address, shown on its screen
```

It says which robot it reached and opens RViz2 on the real robot in the browser
(`http://localhost:6082/vnc.html?autoconnect=true&resize=scale`). Send goals
with **2D Goal Pose**, or drive with the keyboard (the commands pass the
robot's collision monitor):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_smoothed
```

Only topics cross the link. The bridge carries services and actions only
between CycloneDDS nodes, and the robot uses Fast DDS, so a goal sent as an
action (`ros2 action send_goal`, or Nav2's own RViz2 tool and panel) doesn't
reach the robot: **2D Goal Pose** publishes the `/goal_pose` topic, which
does. By default the laptop sends only `/goal_pose` and `/cmd_vel_smoothed`;
`robot_link IP --all` sends every topic. `robot_link --stop` disconnects.

## Known limitations

- The classic gait has not navigated on a real robot yet. The stop boxes in
  `config/nav2_classic_robot.yaml` are narrower than the body (from the
  simulated course): widen them before the classic gait navigates on a robot.
- The classic gait often stops on the mound when it is given a single goal
  past it. Give it waypoints along the passages' centre lines with
  `NavigateThroughPoses`, as `course_run`'s `steps_route` does.
- The LiDAR's mount differs between this package's description (from the
  MuJoCo model, 4.3 cm ahead of the body's centre) and `mini_pupper_4_navigation`'s
  LiDAR launch file. Measure your robot's before mapping with it.
- `check` counts messages per simulated second in simulation; on the robot, per second.
- `check navigation` tests the lifecycle states only: it passes even if a Nav2
  node runs on the wrong clock.

## Package contents

- `launch/`: one launch file per layer, `stack.launch.py` and
  `starter.launch.py`.
- `mini_pupper_4_bringup/check.py`: the `check` tool.
- `mini_pupper_4_bringup/odometry_node.py`: the `odometry` node;
  `stall_watch.py`: its stall rule.
- `mini_pupper_4_bringup/behavior_footprint.py`: the `behavior_footprint` node.
- `mini_pupper_4_bringup/mode.py`: `MP4_MODE` and the gait names.
- `scripts/`: the robot's one-command start (`start_robot.sh`,
  `start_robot_lib.sh`), `install_robot.sh`, `calibrate_robot.sh` (with its
  helper `calibrate_robot.py`), `estop.py`, `cancel_goal.sh`,
  `turn_test.py` and `count_publishers.py`.
- `config/ekf.yaml`: the EKF's parameters.
- `config/nav2_rl_robot.yaml`, `config/nav2_rl_robot_fast.yaml`,
  `config/nav2_rl_robot_slopes.yaml`, `config/nav2_classic_robot.yaml`: Nav2 on
  the robot.
- `config/slam_robot.yaml`: SLAM Toolbox for narrow passages, on the robot and
  in simulation.
- `config/stack.rviz`: the RViz2 view in simulation, sized to fill the workshop
  desktop (1600 x 900): a 3D view of the robot's model, the scan, the map and
  Nav2's costmaps and plans, with the **2D Goal Pose** tool.
- `test/`: tests of the stall watch and the back-up footprint.

In simulation the Nav2 parameters files are `mini_pupper_4_mujoco`'s
`config/nav2_rl_walker.yaml` and `config/nav2_stanford.yaml`.

See [PROVENANCE.md](PROVENANCE.md) for source attribution.
