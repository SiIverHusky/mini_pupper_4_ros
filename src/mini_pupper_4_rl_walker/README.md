# mini_pupper_4_rl_walker

Use this package to walk the Mini Pupper 4 SKU2 with the RL walking policy
from `mini_pupper_4_policies`. The `walker` node has the same interface as the
Stanford controller in `mini_pupper_4_control`: it reads velocity commands on
`/cmd_vel` and publishes joint targets for the joint trajectory topic.

Use it with the MuJoCo simulator in `mini_pupper_4_mujoco`, which starts it
with `locomotion:=rl`. The node publishes joint targets only; it does not drive
physical motors.

## Prerequisites

The node runs the policy with the `mp4_rl` and `mp4_sim` Python packages.
Install them as described in the
[mini_pupper_4_mujoco README](../mini_pupper_4_mujoco/README.md#prerequisites):
`mp4-sim` at tag `v0.2.0` and `mp4-rl` at commit
`64021d25e2c31798e64d59916ecb94ed6aa60041`, both with `pip install --no-deps`.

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
| `/imu/data` | `sensor_msgs/Imu` | subscribed | Orientation and angular velocity. |
| `/joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | published | One point, 12 joints, every 20 ms. |
| `/locomotion/state` | `std_msgs/String` | published | `standing`, `walking` or `fallen`, every 20 ms. |

The node publishes nothing until it has received both joint states and IMU
data.

The walker clamps commands to the range it was trained on:

| Field | Limit |
| --- | --- |
| `linear.x` | ±0.12 m/s |
| `linear.y` | ±0.08 m/s |
| `angular.z` | ±0.6 rad/s |

A command with a non-finite value is replaced by zero. When no command arrives
for `command_timeout` seconds, the command becomes zero and the walker stands
and balances in place.

When the body tilts more than 60 degrees, the node reports `fallen` and sends
the stand pose instead of the policy's targets. It returns to the policy once
the body is upright again. The get-up policy is not included yet, so a fallen
robot does not stand up by itself; in simulation, reset it with `/mujoco/reset`.

## Configure the node

| Parameter | Default | Use |
| --- | --- | --- |
| `policy_dir` | `mini_pupper_4_policies` share, `policies/walker` | Folder with the walking policy's `policy.npz`. |
| `command_timeout` | `0.5` | Seconds without a command before the command becomes zero. |
| `trajectory_topic` | `/joint_trajectory_controller/joint_trajectory` | JointTrajectory output topic. |

## Understand how the policy is loaded

`walker.py` loads `policy.npz` from `policy_dir` with `mp4_rl`'s numpy policy
reader and checks it:

1. The policy must be a walking policy.
2. The policy's calibration must match the SKU2 calibration contract in
   `mp4_sim`; the walker refuses to start otherwise.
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
- `mini_pupper_4_rl_walker/walker_node.py`: the `walker` node.
- `test/parity_play.py`: the comparison with the RL tutorial's `play.py`.

See [PROVENANCE.md](PROVENANCE.md) for source attribution.
