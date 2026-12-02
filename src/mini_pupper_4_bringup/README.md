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

Then send a goal with RViz2's **Nav2 Goal** button, or from a terminal:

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
(a Nav2 parameters file of your own), `turn_wz` and `turn_creep` (see the
[RL walker's README](../mini_pupper_4_rl_walker/README.md)), and on the robot
`policies`, `scale`, `port`, `lidar` and `servo_mode`.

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
  tree (at 20 ms the busy Pi missed it and every recovery failed at once).
  `config/nav2_rl_robot_slopes.yaml` is for a course with slopes: it never
  turns on the spot.
- SLAM uses this package's `config/slam_robot.yaml` for both gaits: the
  simulation's `slam_maze.yaml` with SLAM Toolbox's default scan-matching
  window, 0.5 m. On steps the walked odometry over-counts, and the 0.2 m window
  let the map drift 0.3 m.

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

`install_robot.sh` installs ROS 2 packages and the `mp4-sim` and `mp4-rl` Python
packages (without MuJoCo or PyTorch), builds the workspace in `~/ros2_ws`, gives
your user a real-time priority limit, turns Ubuntu's automatic updates off (an
upgrade during a walk can starve the driver; `KEEP_UPDATES=1` leaves them on)
and saves the robot's ROS domain in `~/.mp4_env`. Give each robot its own
domain, and set the same one on the laptop that runs RViz2.

Put the robot on the floor, then, inside `tmux` on the Pi:

```bash
S=$(ros2 pkg prefix mini_pupper_4_bringup)/share/mini_pupper_4_bringup/scripts
bash $S/start_robot.sh                            # goals typed in, or clicked in RViz2
GOALS="0.5,0 0.5,0.5,90" bash $S/start_robot.sh   # goals x,y[,heading deg] in turn
```

The start:

1. refuses an unset ROS domain, a servo or LiDAR port that something else
   holds, and a locomotion node that is already running;
2. starts `stack.launch.py` with the legs idle (the servo board holds the
   stand), records a `ros2 bag`, and waits for the driver's report and for
   Nav2. It stops if the driver would refuse to arm (for example another
   robot's calibration: export this robot's policies and pass
   `POLICIES=folder`) or if the driver or the walker has no real-time priority;
3. asks for one Enter ("hands off"), arms the legs and checks that the driver
   streams;
4. sends each goal in the map's frame, which starts at the robot's start pose
   (x ahead, y to the left, metres), with a 180 s timeout, and checks the driver
   after each. A goal that Nav2 has not started within 20 s (`ACCEPT_S`) is
   sent once more;
5. at the end stops the driver gracefully and saves the map.

Ctrl-C cancels the goal and turns the servos off; the robot then stays limp
until you press Enter, and the servo board stands it up about 2 s later. If the
driver does not confirm the e-stop within 2 s, the start stops everything at
once and the board stands the robot up about 2 s later: hold the robot. Keep
an e-stop open in a second terminal (every Enter turns the servos off), and
use `cancel_goal.sh` to give up one goal without ending the start:

```bash
python3 $S/estop.py
bash $S/cancel_goal.sh
```

The logs of each start, the bag, the goals' results and the map are in
`~/mp4_runs/start_<date>_<time>/`. The start's settings are environment
variables, listed at the top of `start_robot.sh`: for example `NAV=slopes` for
a course with slopes, `SCALE` for the robot's odometry scale, `SERVO_MODE`,
`TURN_WZ`.

`turn_test.py` checks the turns on the spot of an armed robot without Nav2:
run it in another terminal while the start waits for a goal, with
`TURN_WZ=0` given to the start so the rates are as sent:

```bash
python3 $S/turn_test.py turns.json after_walk
```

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
- `mini_pupper_4_bringup/odometry_node.py`: the `odometry` node.
- `mini_pupper_4_bringup/mode.py`: `MP4_MODE` and the gait names.
- `scripts/`: the robot's one-command start (`start_robot.sh`,
  `start_robot_lib.sh`), `install_robot.sh`, `estop.py`, `cancel_goal.sh`,
  `turn_test.py` and `count_publishers.py`.
- `config/ekf.yaml`: the EKF's parameters.
- `config/nav2_rl_robot.yaml`, `config/nav2_rl_robot_slopes.yaml`,
  `config/nav2_classic_robot.yaml`: Nav2 on the robot.
- `config/slam_robot.yaml`: SLAM Toolbox on the robot.

In simulation the Nav2 parameters files are `mini_pupper_4_mujoco`'s
`config/nav2_rl_walker.yaml` and `config/nav2_stanford.yaml`. The SLAM settings
for narrow passages are `mini_pupper_4_mujoco`'s `config/slam_maze.yaml`, and
the RViz2 configuration is `mini_pupper_4_navigation`'s `rviz/maze.rviz`.

See [PROVENANCE.md](PROVENANCE.md) for source attribution.
