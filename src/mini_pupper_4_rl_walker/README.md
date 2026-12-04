# mini_pupper_4_rl_walker

Use this package to walk the Mini Pupper 4 SKU2 with the RL walking policy
from `mini_pupper_4_policies`, and to get it back on its feet after a fall
with the RL get-up policy from the same package. The `walker` node has the
same interface as the Stanford controller in `mini_pupper_4_control`: it reads
velocity commands on `/cmd_vel` and publishes joint targets for the joint
trajectory topic.

Use it with the MuJoCo simulator in `mini_pupper_4_mujoco`, which starts it
with `locomotion:=rl`. The node publishes joint targets only; on the robot,
`mini_pupper_4_driver` sends them to the servos. The get-up policy needs
`python3-serial` (the runner's link module is imported with it).

## Prerequisites

The node runs the policy with the `mp4_rl` and `mp4_sim` Python packages.
Install them as described in the
[mini_pupper_4_mujoco README](../mini_pupper_4_mujoco/README.md#prerequisites):
`mp4-sim` at tag `v0.2.0` and `mp4-rl` at commit
`64021d25e2c31798e64d59916ecb94ed6aa60041`, both with `pip install --no-deps`.
The get-up imports the runner from `mp4_rl`, which also needs `pyserial`
(`sudo apt install python3-serial` if it is missing).

Build and source the workspace:

```bash
build_ws
source ~/ros2_ws/install/setup.bash
```

## Start the walker

Start it with the simulated maze:

```bash
ros2 launch mini_pupper_4_mujoco maze.launch.py locomotion:=rl
```

Or run the node on its own when joint states, IMU and a joint target consumer
are already running:

```bash
ros2 run mini_pupper_4_rl_walker walker --ros-args -p use_sim_time:=true
```

Send commands from a second sourced terminal:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.08}, angular: {z: 0.0}}"
```

Watch the walker's state:

```bash
ros2 topic echo /locomotion/state
```

## Understand the inputs and outputs

| Topic | Type | Direction | Notes |
| --- | --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | subscribed | `linear.x`, `linear.y`, `angular.z`. |
| `/joint_states` | `sensor_msgs/JointState` | subscribed | Expected at 200 Hz; each message is one 5 ms joint sample. |
| `/imu/data` | `sensor_msgs/Imu` | subscribed | Orientation, angular velocity and linear acceleration. |
| `/stall` | `std_msgs/Bool` | subscribed | Only with `burst_vx`: the odometry's stall watch. |
| `/joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | published | One point, 12 joints, every 20 ms. |
| `/locomotion/state` | `std_msgs/String` | published | `standing`, `walking`, `fallen` or `getting_up`, every 20 ms. |

The node publishes nothing until it has received both joint states and IMU
data.

The walker clamps commands to the range it was trained on:

| Field | Limit |
| --- | --- |
| `linear.x` | ±0.12 m/s; forward up to `vx_max` (at most 0.20 m/s) |
| `linear.y` | ±0.08 m/s |
| `angular.z` | ±0.6 rad/s while walking; ±1.2 rad/s turning on the spot |

A turn on the spot is a command with `linear.x` and `linear.y` both below
0.01 m/s; the walker was trained to turn on the spot up to 2.0 rad/s.

On the robot, a slow turn on the spot right after walking forward often does
not start: the policy stands still. `turn_wz` sends every turn on the spot of
at least 0.2 rad/s at least that fast (the bringup's launch files use 1.0 rad/s,
in simulation too: the Nav2 settings for the RL walker rely on it).
`turn_creep` adds a slight forward speed to such a turn; it is off by default.

Three options help a walker that is held at an obstacle; all are off by
default:

- `vx_max` raises the forward cap from 0.12 m/s, up to 0.20 m/s: the walker
  was trained on forward commands up to 0.20 m/s on flat and rough ground, and
  up to 0.12 m/s on stairs.
- `burst_vx`: when the odometry's stall watch reports a walk in place on
  `/stall`, forward commands are sent at least this fast for `burst_s` seconds
  (3 s), once per stall.
- `climb_vx`: while the body's tilt, averaged over 1 s, is above
  `climb_tilt_deg` (9 degrees: on a step or a slope; the gait alone stays under
  about 8), any nonzero command walks forward at least this fast, keeping its
  turn, until the average falls 2 degrees below the threshold. A turn on the
  spot does not get a robot over a step. Backing up stays backing up.

A command with a non-finite value is replaced by zero. When no command arrives
for `command_timeout` seconds, the command becomes zero and the walker stands
and balances in place.

## Understand the get-up

The node switches between the walking and the get-up policy with the rules and
constants of the robot's runner in `mini_pupper_4_rl`, imported from its
`mp4_rl.deploy.runner` package (`getup.py`):

1. A complementary filter of the gyro and the accelerometer gives the tilt.
2. A fall is a tilt over 60 degrees for 0.3 s, or over 45 degrees while
   turning faster than 2 rad/s. The get-up policy takes over and `cmd_vel` is
   ignored.
3. If the robot is still tilted over 45 degrees one second after the get-up
   policy's 4-second phase clock has run out, the clock restarts.
4. When the robot is upright and still with its joints near the stand pose,
   the walker takes over again.
5. After `getup_timeout` seconds in one get-up, or a fall after `getup_max`
   get-ups, the node gives up: it reports `fallen` and stops publishing, and
   the robot holds its last targets.

`/locomotion/state` is `getting_up` during a get-up, and `fallen` while the
robot lies tilted over 60 degrees in a get-up or after the node has given up.

To try it in simulation, start the robot lying, or put it down lying, and
watch the state:

```bash
ros2 launch mini_pupper_4_mujoco maze.launch.py locomotion:=rl spawn_pose:=left
ros2 topic pub --once /mujoco/reset_pose std_msgs/msg/String "{data: back}"
ros2 topic echo /locomotion/state
```

## Configure the node

| Parameter | Default | Use |
| --- | --- | --- |
| `policy_dir` | `mini_pupper_4_policies` share, `policies/walker` | Folder with the walking policy's `policy.npz`. |
| `getup_policy_dir` | `mini_pupper_4_policies` share, `policies/getup` | Folder with the get-up policy's `policy.npz`. |
| `getup_timeout` | `20.0` | Seconds in one get-up before the node gives up. |
| `getup_max` | `10` | Get-ups before a further fall makes the node give up; `0`: the first fall ends walking (restart the node). |
| `getup_phase_restart` | `1.0` | Seconds after the phase clock's end before it restarts while still tilted; `0`: never. |
| `command_timeout` | `0.5` | Seconds without a command before the command becomes zero. |
| `turn_wz` | `0.0` | Slowest turn on the spot sent, in rad/s (up to 1.2); `0`: as commanded. |
| `turn_creep` | `0.0` | Forward speed in m/s added to a turn on the spot; `0`: off. |
| `vx_max` | `0.12` | Forward speed cap in m/s, up to 0.20. |
| `burst_vx`, `burst_s` | `0.0`, `3.0` | Forward speed in m/s for `burst_s` seconds after a reported stall; `0`: off. |
| `climb_vx`, `climb_tilt_deg` | `0.0`, `9.0` | Forward speed in m/s while the 1 s mean tilt is over `climb_tilt_deg`; `0`: off. |
| `rt_priority` | `0` | 1-99: run the node under `SCHED_FIFO` (on the robot, so the policy keeps its 50 Hz); needs an rtprio limit. |
| `trajectory_topic` | `/joint_trajectory_controller/joint_trajectory` | JointTrajectory output topic. |

## Understand how the policy is loaded

`walker.py` loads `policy.npz` from `policy_dir` with `mp4_rl`'s numpy policy
reader and checks it:

1. The policy must be a walking policy.
2. The robot's calibration travels with the policy: the folder's
   `*_contract.json`, as on the robot's runner. A folder without one is
   refused, and so is a walker and get-up pair whose calibration files
   differ. The policy's calibration must match that contract. To run a robot
   with its own calibration, export its policies with
   `mp4_rl.common.export --from-policy ... --contract ...` (see the
   `mini_pupper_4_rl` documentation) and give the folders to the node.
3. The action decoder takes its band, bounds, stand offset and filter from the
   policy's metadata, and the observation history length from the same
   metadata.

Every 20 ms the walker builds the observation from the gyro, gravity in the
body frame, the clamped command, the joint angles and velocities relative to
the stand, and the previous action, and runs the policy. The knee's servo angle
is converted to and from the URDF joint angle through the knee rod's
coefficients in the calibration contract. This is the same code that the
robot's runner in `mini_pupper_4_rl` uses.

## Check against the RL tutorial

`test/parity_play.py` checks that `mini_pupper_4_mujoco`'s simulator and this
walker reproduce `play.py` from the public
[Mini Pupper RL tutorial](https://github.com/ugsfume/mini-pupper-rl-tutorial)
on the same commands. It does not use ROS and is not run by `colcon test`.

```bash
git clone https://github.com/ugsfume/mini-pupper-rl-tutorial.git ~/mini-pupper-rl-tutorial
source ~/ros2_ws/install/setup.bash
python3 ~/ros2_ws/src/mini_pupper_4_rl_walker/test/parity_play.py \
  ~/mini-pupper-rl-tutorial/how ~/ros2_ws/src/mini_pupper_4_policies/policies/walker
```

Both simulations walk the same 8-second command sequence. The script prints
the largest base-position and joint-angle differences and exits with `0` when
both are below `1e-6`.

## Package contents

- `mini_pupper_4_rl_walker/walker.py`: the policy, observation and joint
  conversion, without ROS.
- `mini_pupper_4_rl_walker/getup.py`: fall detection and the switching
  between the walking and the get-up policy, without ROS.
- `mini_pupper_4_rl_walker/walker_node.py`: the `walker` node.
- `test/parity_play.py`: the comparison with the RL tutorial's `play.py`.
- `test/test_turn_command.py`, `test/test_policy_calibration.py`: unit tests
  without ROS (`python3 -m pytest test/test_turn_command.py
  test/test_policy_calibration.py` with this package on `PYTHONPATH`).

See [PROVENANCE.md](PROVENANCE.md) for source attribution.
