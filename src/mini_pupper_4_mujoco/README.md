# mini_pupper_4_mujoco

Use this package to run the Mini Pupper 4 SKU2 in the maze in MuJoCo instead of
Gazebo. The simulator stands in for the robot: it publishes the joint states,
IMU and LD06 scans that the robot's drivers publish, and it accepts joint
targets on the topic the Stanford controller uses. The servos follow the
measured MD-300 servo model from
[mini_pupper_4_sim](https://github.com/mangdangroboticsclub/mini_pupper_4_sim),
and the maze is built from the course mesh used by the Gazebo world.

Drive the robot with either locomotion node:

- `rl`: the RL walker from `mini_pupper_4_rl_walker`;
- `stanford`: the Stanford gait from `mini_pupper_4_control`.

The simulator is this package; on the robot, `mini_pupper_4_driver` takes its place.

## Prerequisites

Install the Python packages the simulator needs. None of them are ROS packages;
install them with pip:

```bash
sudo apt install python3-serial
pip install --user --break-system-packages "mujoco==3.7.0"
pip install --user --break-system-packages --no-deps \
  "mp4-sim @ git+https://github.com/mangdangroboticsclub/mini_pupper_4_sim.git@v0.2.0" \
  "mp4-rl @ git+https://github.com/mangdangroboticsclub/mini_pupper_4_rl.git@64021d25e2c31798e64d59916ecb94ed6aa60041"
```

| Package | Version | Used for |
| --- | --- | --- |
| `mujoco` | `3.7.0` | Physics and rendering |
| `mp4-sim` | tag `v0.2.0` | Robot model, servo model, calibration |
| `mp4-rl` | commit `64021d25e2c31798e64d59916ecb94ed6aa60041` | RL walker policy code |

Use `--no-deps` for `mp4-sim` and `mp4-rl`. `mp4-sim` declares `torch`, which
this package does not use; the modules used here need only `numpy` and
`mujoco`.

Build and source the workspace:

```bash
build_ws
source ~/ros2_ws/install/setup.bash
```

## Start the simulated maze

Stop Gazebo and other locomotion launches. Then run one of:

```bash
# RL walker, SLAM Toolbox and Nav2
ros2 launch mini_pupper_4_mujoco maze.launch.py locomotion:=rl nav:=true

# Stanford gait, SLAM Toolbox and Nav2
ros2 launch mini_pupper_4_mujoco maze.launch.py locomotion:=stanford nav:=true
```

To try the navigation near walls without the ridge, the mound and the steps,
start a flat layout of walls instead of the maze, with one of its starts:

```bash
ros2 launch mini_pupper_4_mujoco maze.launch.py locomotion:=rl nav:=true layout:=u_maze spawn:=down
```

Add `rviz:=true` to open RViz2 on the RViz2 desktop. Without `nav:=true`, only
the simulator, the scan filter, `robot_state_publisher` and the locomotion
node start. Drive the robot from a second sourced terminal:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p speed:=0.08 -p turn:=0.5
```

Put the robot back at its start pose:

```bash
ros2 topic pub --once /mujoco/reset std_msgs/msg/Empty "{}"
```

Test the RL walker's get-up: put the robot down lying at its start point, or
push it (a push does not always knock it over):

```bash
ros2 topic pub --once /mujoco/reset_pose std_msgs/msg/String "{data: left}"
ros2 topic pub --once /mujoco/push geometry_msgs/msg/Vector3 "{x: 0.0, y: 2.0, z: 0.0}"
```

### Set launch options

Show all options:

```bash
ros2 launch mini_pupper_4_mujoco maze.launch.py --show-args
```

| Argument | Default | Use |
| --- | --- | --- |
| `locomotion` | `rl` | `rl` (RL walker) or `stanford` (Stanford gait). |
| `layout` | `maze` | `maze`, `maze_steps` (no ridge or mound), `maze_stairs`, `maze_stairs3`, `maze_pillar_a`/`_b`/`_c` (a staircase, in a room), or a flat layout of walls: `maze_walls`, `u_maze`, `grid35`, `grid30`; see below. |
| `spawn` | `left_top` | Start pose, one of the layout's starts; see `STARTS` and `LAYOUTS` in `course.py`. |
| `spawn_pose` | empty | Start standing, or lying: `left`, `right`, `back`, `nose` or `midfall` (see `FALLEN_POSES` in `sim.py`). |
| `odom` | `ground_truth` | Source of `odom -> base_link`: `ground_truth` or `fused`; see below. |
| `odom_scale` | empty | With `odom:=fused`: the gait's achieved / commanded speed; empty: the value measured in simulation. |
| `nav` | `false` | Start SLAM Toolbox and Nav2. |
| `nav_params` | depends on `locomotion` | Nav2 parameters file. |
| `slam_params` | depends on `locomotion` | SLAM Toolbox parameters file. |
| `rviz` | `false` | Start RViz2 with Nav2. |
| `real_time_factor` | `1.0` | Target ratio of simulated to wall-clock time. |
| `record` | empty | Save the robot's state to this `.npz` path for a video. |
| `lidar_min` | `0.02` | Minimum range of the simulated LiDAR in metres. |
| `imu_attitude` | `simulator` | IMU orientation: `simulator` (the true one) or `filter` (what the robot can estimate; see below). |
| `gyro_bias` | `[0.0, 0.0, 0.0]` | With `imu_attitude:=filter`: a constant bias added to the gyro, rad/s. |
| `gyro_noise` | `0.0` | With `imu_attitude:=filter`: white noise added to the gyro, rad/s (one sigma). |
| `seed` | `0` | The simulator's noise seed (LiDAR, gyro): give repeated runs different seeds. |
| `servo_kp_scale` | `1.0` | The servos' position gain times this: `0.5` for servos softer than the measured ones. |
| `turn_wz` | `1.0` | The slowest turn on the spot the RL walker sends, rad/s (as on the robot: the RL walker's Nav2 file relies on it); `0`: as commanded. |
| `climb_vx`, `burst_vx` | `0.0` | The RL walker's climb assist and stall burst, m/s; `0`: off. See the [RL walker's README](../mini_pupper_4_rl_walker/README.md). |
| `stall` | `off` | With `odom:=fused`: the odometry's stall watch, `off`, `log` or `on`; see the [bringup's README](../mini_pupper_4_bringup/README.md). |

`nav_params` defaults to `config/nav2_rl_walker.yaml` for `rl` and to
`config/nav2_stanford.yaml` for `stanford`. `slam_params` defaults to
`mini_pupper_4_bringup`'s `config/slam_robot.yaml` for `rl` and to
`mini_pupper_4_navigation`'s `config/slam_toolbox.yaml` for `stanford`. A Nav2
file whose behaviour server reads `behavior_footprint` (the RL walker's does)
also starts `mini_pupper_4_bringup`'s `behavior_footprint` node.

`odom:=ground_truth` publishes `odom -> base_link` from the simulator's true
pose. `odom:=fused` estimates it the way the robot can: leg odometry from the
walking command times a measured scale, and the gyro's turn rate, fused in an
EKF. It starts the odometry layer of
[`mini_pupper_4_bringup`](../mini_pupper_4_bringup/README.md), which must be in
the same workspace. Use it with `imu_attitude:=filter` for an IMU like the
robot's:

```bash
ros2 launch mini_pupper_4_mujoco maze.launch.py locomotion:=rl nav:=true \
  odom:=fused imu_attitude:=filter gyro_noise:=0.003
```

Any other value publishes no `odom -> base_link` transform, so SLAM and Nav2
have no robot pose.

`imu_attitude:=filter` publishes the orientation the robot can estimate itself
instead of the simulator's true one: roll and pitch from the complementary
filter of the robot's runner in `mini_pupper_4_rl` (`GravityFilter`), yaw
integrated from the gyro, so it drifts as on the robot. Add `gyro_bias` and
`gyro_noise` to make the gyro more like a real one.

Start poses (`spawn`), all facing `+x` unless noted:

| Name | Pose (x, y, yaw) | Use |
| --- | --- | --- |
| `left_top` | `(-0.55, 0.19, 0)` | Upper part of the start area. |
| `left_bottom` | `(-0.55, -0.19, 0)` | Lower part of the start area. |
| `left_bottom_north` | `(-0.55, -0.19, 1.5708)` | Lower part, facing the way out of the start area. |
| `maze_launch` | `(-0.55, 0.0, 0)` | The spawn point of `mini_pupper_4_navigation`'s Gazebo `maze.launch.py`. |
| `wall_nose`, `wall_side`, `wall_mid`, `wall_lower` | see `course.py` | Touching a wall, for testing recovery. |

Layouts (`layout`, `LAYOUTS` in `course.py`). The flat ones have 250 mm high,
25 mm thick walls and nothing else; each has its own starts and targets:

| Layout | What | Starts | Targets |
| --- | --- | --- | --- |
| `maze` | The maze: walls, ridge, mound, steps, platform. | the table above | `course_run`'s own (below) |
| `maze_steps` | The maze without the ridge and the mound. | the table above | `platform_north` |
| `maze_stairs` | `maze_steps` with a staircase of four 50 mm treads (risers 20, 10, 10, 10 mm, then the platform's 10 mm edge), in a room of 1 m high walls about 1.5 m away. | the table above | `platform_low`, `platform_north` |
| `maze_stairs3` | `maze_stairs` with a 30 mm first riser, a step the RL walker should fail. | the table above | `platform_low`, `platform_north` |
| `maze_pillar_a`, `_b`, `_c` | `maze_stairs` with one 50 mm pillar: past the lower notch's corner, in the open middle, before the stairs. | the table above | `platform_low`, `platform_north` |
| `maze_walls` | The maze's walls on a flat floor. | the table above | `goal`, `steps_foot`, `middle`, `start` |
| `u_maze` | A U of two 0.35 m arms, 1.0 m long, a 0.35 m opening under the centre wall. | `down`, `centre_wall`, `top_wall` | `goal` |
| `grid35`, `grid30` | A small maze of 4 x 3 cells, passages 0.35 m or 0.30 m wide, with dead ends. | `nw`, `nw_west`, `dead_end`, `se` | `se`, `dead_end`, `nw`, `mid` |

Change `U_MAZE` or `MAZE_OPEN` in `course.py` to match a course of your own.
`python3 -m mini_pupper_4_mujoco.course u_maze` prints a layout's walls,
starts and targets as JSON.

## Understand the topics

| Topic | Type | Direction | Notes |
| --- | --- | --- | --- |
| `/clock` | `rosgraph_msgs/Clock` | published | Simulated time, every 5 ms. All nodes use simulation time. |
| `/joint_states` | `sensor_msgs/JointState` | published | 200 Hz, 12 joints, URDF names. |
| `/imu/data` | `sensor_msgs/Imu` | published | 100 Hz, frame `imu_link`: orientation (see `imu_attitude`), gyro, accelerometer. |
| `/scan_raw` | `sensor_msgs/LaserScan` | published | 10 Hz, frame `lidar_link`, 450 beams, `lidar_min` to 8 m. |
| `/scan` | `sensor_msgs/LaserScan` | published | `/scan_raw` levelled with the IMU by `scan_tilt_filter`. |
| `/scan_costmap` | `sensor_msgs/LaserScan` | published | `/scan` while the body tilts less than 5 degrees, for the costmaps. |
| `/ground_truth/odom` | `nav_msgs/Odometry` | published | 50 Hz, the simulator's true pose of `base_link`. |
| `/tf` `odom -> base_link` | | published | The true pose, with `odom:=ground_truth`. |
| `/joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | subscribed | Joint targets from the locomotion node; the first point is applied. |
| `/mujoco/reset` | `std_msgs/Empty` | subscribed | Put the robot back at the start pose (lying if `spawn_pose` is set). |
| `/mujoco/reset_pose` | `std_msgs/String` | subscribed | Put the robot back at the start point, standing (`""` or `stand`) or lying in one of `FALLEN_POSES`. |
| `/mujoco/push` | `geometry_msgs/Vector3` | subscribed | Add `(x, y)` m/s to the body's velocity, in its heading frame (x forward, y left). |
| `/cmd_vel` | `geometry_msgs/Twist` | to the locomotion node | From Nav2 or teleop. |

`scan_tilt_filter` removes beams that hit the floor or an obstacle below the
LiDAR when the body tilts on the ridge, the mound or the steps, so SLAM and the
costmaps do not mark them as walls. While the body tilts more than 40 degrees,
the robot has fallen and the filter sends no scans: a lying robot's LiDAR sees
the floor as walls. With `beams` set (the robot uses 500), it also resamples
every scan to that many beams: the LD06 returns a slightly different count each
turn, and SLAM Toolbox drops scans whose count differs from its first.
The costmaps get their own copy, `/scan_costmap`, only while the body tilts
less than `costmap_max_tilt_deg` (5 degrees): on stairs the levelled beams
still draw obstacles that are not there, and the planner then finds no way
back. SLAM and the collision monitor keep every scan.
`robot_state_publisher` publishes the
robot's link transforms from `urdf/mini_pupper_4.urdf.xacro`.

## Run a scored test

With Nav2 active, run `course_run` in a second sourced terminal. It sends one
goal or route to Nav2, watches `/ground_truth/odom`, and reports the result:

```bash
# RL walker: the raised goal platform
ros2 run mini_pupper_4_mujoco course_run --ros-args \
  -p target:=platform -p timeout:=240.0 -p out:=run1.json

# Stanford gait: the foot of the steps
ros2 run mini_pupper_4_mujoco course_run --ros-args -p target:=steps_foot
```

| Target | Goal | Pass |
| --- | --- | --- |
| `platform` | `(0.55, -0.10)` on the platform, `NavigateToPose` | The body stands on the platform. |
| `steps_foot` | `(0.055, -0.175)`, 0.12 m before the first step, `NavigateToPose` | The body is within 0.12 m of the goal. |
| `steps_route` | The same goal through waypoints on the passages' centre lines, `NavigateThroughPoses` | As `steps_foot`. |

On a flat layout, pass `layout:=` and one of its targets. The run passes when
Nav2 reports arrival and the body's centre is within 0.15 m of the target
(`radius:=` changes it). The goal's heading is the target's own, or the
direction from the start, or `goal_yaw:=` (rad):

```bash
ros2 run mini_pupper_4_mujoco course_run --ros-args -p layout:=u_maze -p target:=goal
```

A run fails on a fall (tilt over 60 degrees), when Nav2 ends the goal without
a pass, or after `timeout` simulated seconds (default `240.0`). `course_run`
waits up to 120 seconds for the Nav2 action server.

The result is printed as one JSON line, and the exit code is `0` on a pass and
`1` otherwise:

| Field | Meaning |
| --- | --- |
| `target` | The target name. |
| `result` | `pass`, `fall`, `timeout`, `nav2_status_N` (the Nav2 goal status), `goal_rejected` or `nav2_unavailable`. |
| `sim_s`, `wall_s` | Simulated and wall-clock duration in seconds. |
| `final` | Final `[x, y, z, tilt_deg]`. |
| `tilt_max` | Largest tilt in degrees. |
| `held_s`, `held_from` | The longest time the robot stood still (under 0.01 m/s and 0.05 rad/s) while the goal was active, and when that began: the robot held at a wall. |
| `layout`, `goal`, `radius`, `start`, `dist` | On a flat layout: the goal sent, the pass radius, the start pose and the final distance to the target. |

With `-p out:=FILE`, the same result is also written to `FILE` together with
`path`, the base position `[t, x, y, z]` once per simulated second.
`nav2_status_4` means Nav2 reported success but the robot did not pass.

## Record a video

Pass `record:=` to the launch file. The simulator saves the robot's state about
30 times a second to that file while it runs and when it stops:

```bash
ros2 launch mini_pupper_4_mujoco maze.launch.py locomotion:=rl nav:=true \
  record:=$HOME/run1.npz
```

Render it with `render_run`, which does not need ROS. It needs MuJoCo
rendering and `ffmpeg`. Use `MUJOCO_GL=egl` on a machine with a GPU or
`MUJOCO_GL=osmesa` for software rendering:

```bash
MUJOCO_GL=egl python3 -m mini_pupper_4_mujoco.render_run \
  $HOME/run1.npz $HOME/run1.mp4 --speed 4 --title "RL walker"
```

The video shows the whole layout from above on the left and a camera following
the robot on the right. A bar along the bottom shows the elapsed time.

The recording also holds the robot's contact force on the layout's walls
(`wall_f`, the largest over each 35 ms sample, in N). `scoring.py` turns it
into the largest force and the time above a threshold, and finds the longest
time the robot stood still, without ROS or MuJoCo:

```python
import numpy as np
from mini_pupper_4_mujoco import scoring
rec = np.load("run1.npz")
print(scoring.wall_force_stats(rec["t"], rec["wall_f"], threshold=1.0))   # largest N, s above 1 N, s in contact
print(scoring.held_from_recording(rec["t"], rec["qpos"]))                 # longest still stretch (s), when it began
```

## Configure Nav2

Each locomotion has its own parameters file, based on
`mini_pupper_4_navigation/config/nav2.yaml`. `mini_pupper_4_bringup`'s
navigation layer uses the same files:

- `config/nav2_rl_walker.yaml` for the RL walker;
- `config/nav2_stanford.yaml` for the Stanford gait, with the same values and a
  behaviour tree for routes.

Both use Regulated Pure Pursuit with a minimum speed of 0.08 m/s: on the
ridge's 29-degree far slope the RL walker cannot walk slower. The RL walker's
file keeps it off walls:

- a heading error above 0.3 rad is turned on the spot at 0.6 rad/s first: a
  tight forward arc beside a wall is held by the forward stop box, a turn on
  the spot is not;
- plans keep the body's centre 0.06 m from every wall and wall end, on 2.5 cm
  cells, and prefer the middle of a passage;
- the collision monitor stops motion toward a wall only (the forward box is the
  body's width, 3 cm past the nose) and never stops a turn on the spot;
- a goal counts as reached within 0.10 m.

The RL walker's file has the robot's settings
(`mini_pupper_4_bringup/config/nav2_rl_robot.yaml`) at 0.12 m/s, and acts on a
stalled robot quickly: no progress of 0.10 m in 8 s on SLAM's map pose
(`MapProgressChecker` from `mini_pupper_4_nav_plugins`; the odometry counts a
walk in place as progress) starts the recoveries of
`config/navigate_to_pose_fast.xml`, which never waits. The back-up checks its
own, inset footprint (`behavior_footprint`), and the costmaps read only level
scans (`/scan_costmap`).

It goes with `mini_pupper_4_bringup`'s `config/slam_robot.yaml`: SLAM Toolbox
with walls seen from 0.02 m (the LD06's own minimum), 2.5 cm cells and a
sharper scan-matching search, so the map pose stays within a few centimetres
in 0.35 m passages.

The Stanford gait's file follows routes and never turns on the spot; its stop
boxes reach 0.04 m to each side. The behaviour trees `config/navigate_to_pose.xml`
and `config/navigate_through_poses.xml` run the recoveries for every failure,
never spin, and back up 0.08 m at 0.08 m/s; `config/navigate_to_pose_fast.xml`
does the same without retries or waits, up to 12 recoveries per goal. Comments
in each file give the reason for each changed value.

Pass another file with `nav_params:=/path/to/nav2.yaml`.

## Known limitations

- With `odom:=fused` the odometry alone drifts, most on the ridge, where the
  RL walker moves much less than it is commanded; SLAM corrects the drift on
  the map.
- The robot can still touch the walls when it turns on the spot in a dead end
  of a 0.30 m passage.
- The Stanford gait cannot climb the steps, so its goal is the foot of the
  steps.
- The RL walker's Nav2 file turns on the spot, which the walker cannot do on
  the ridge's far slope; there it can stand for several seconds before Nav2
  gets it walking again.
- The LiDAR has no collision shape: a robot lying on its back rests on its
  body, not on the LiDAR as the real robot does.

## Package contents

- `launch/maze.launch.py`: simulator, scan filter, robot state publisher,
  locomotion node, and optional SLAM, Nav2 and RViz2.
- `mini_pupper_4_mujoco/sim.py`: the MuJoCo robot, servos, IMU and LiDAR,
  fallen starts and pushes, without ROS.
- `mini_pupper_4_mujoco/course.py`: the maze geometry, the flat layouts, start
  poses, targets and the goal test.
- `mini_pupper_4_mujoco/bridge_node.py`: the `bridge` node.
- `mini_pupper_4_mujoco/scan_tilt_filter.py`: the `scan_tilt_filter` node.
- `mini_pupper_4_mujoco/course_run.py`: the `course_run` scored test.
- `mini_pupper_4_mujoco/render_run.py`: video rendering of a recorded run.
- `mini_pupper_4_mujoco/scoring.py`: targets, standing still and wall force,
  without ROS.
- `config/`: Nav2 parameters and behaviour trees.
- `test/test_layouts.py`: checks of the layouts and the wall force, without ROS
  (`python3 -m pytest test/test_layouts.py`).
- `test/test_scan_resample.py`: the scan leveller's resampling to a fixed beam
  count (needs a sourced ROS 2).
- `urdf/mini_pupper_4.urdf.xacro`: the SKU2 description with `lidar_link`,
  `imu_link` and, for RViz2 only, the display with the face on its screen and
  the Raspberry Pi (`display_*_link`, `pi_*_link`).

See [PROVENANCE.md](PROVENANCE.md) for source attribution.
