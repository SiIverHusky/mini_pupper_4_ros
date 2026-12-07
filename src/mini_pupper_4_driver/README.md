# mini_pupper_4_driver

Use this package on the robot's Raspberry Pi to run the Mini Pupper 4 SKU2
with the same ROS topics as the MuJoCo simulator in `mini_pupper_4_mujoco`.
The `driver` node talks to the ESP32 servo board over the robot runner's link
from [mini_pupper_4_rl](https://github.com/mangdangroboticsclub/mini_pupper_4_rl):
it publishes the joint angles and the IMU, and sends the locomotion node's
joint targets to the servos. The link, the checks before arming, the gyro bias,
the stand ramp, the safe stop and the firmware watch are the runner's own code,
imported from the `mp4_rl` Python package.

The driver has walked an SKU2 robot under Nav2 with the RL walker. Start it
publish-only first, with the robot on a stand, and keep an e-stop at hand
(`ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"`).

## Prerequisites

Install `mp4-sim` and `mp4-rl` as described in the
[mini_pupper_4_mujoco README](../mini_pupper_4_mujoco/README.md#prerequisites),
and `pyserial` (`sudo apt install python3-serial`). The driver needs neither
MuJoCo nor a GPU.

The servo board's firmware must speak the runner's link protocol on the Pi's
serial port (`/dev/ttyAMA0` at 921600 baud by default). The driver works with
two firmware styles and finds out which one it has when it opens the link,
without sending anything:

- **Streaming**: the board sends a state frame at 200 Hz from power-on (the
  runner's own firmware).
- **Session**: the board is silent until the Pi sends a frame (the RL link of
  [minipupper_4_mcu](https://github.com/mangdangroboticsclub/minipupper_4_mcu),
  branch `firmware-dev`). The first frame opens a session: the board takes the
  robot from its own gait, holds the servos where they are, and starts sending
  state frames. About 2 s without a frame from the Pi end the session: the
  servos go limp, then the board stands the robot up by itself. This firmware
  has no get-up mode.

On the session style the driver opens the session with a disarmed frame, waits
1 s before its first request, and then sends that disarmed frame at 50 Hz
whenever it is not armed (the keepalive), so the session never ends while the
driver runs.

## Start the driver

Publish only: the driver reads the board and never arms the servos:

```bash
ros2 run mini_pupper_4_driver driver --ros-args -p publish_only:=true
```

Drive the servos from the locomotion node:

```bash
ros2 run mini_pupper_4_driver driver --ros-args -p publish_only:=false
```

Or start publish-only and arm later, once the rest of the stack is up:

```bash
ros2 run mini_pupper_4_driver driver --ros-args -p arm_on_request:=true
ros2 service call /mp4_driver/arm std_srvs/srv/Trigger
```

`mini_pupper_4_bringup`'s `robot.launch.py` starts the driver together with
the LD06 LiDAR, and its `scripts/start_robot.sh` starts the whole robot stack
and arms the legs last.

When it arms, the driver refuses to arm, publishing only, if a step fails:

1. On the streaming style, it probes the firmware for the get-up mode with one
   disarmed frame.
2. It reads the joints as the median of 5 state frames, up to three times. A
   spread above 5 degrees is reported; a median outside a servo's range is
   refused.
3. The runner's preflight: no latched fault, the range flag, a valid IMU, the
   servo gains written and read back, the servo offsets within 1 degree of the
   calibration contract. A latched current or temperature fault from an
   earlier run is cleared once every servo is below 55 degC; a board fault is
   refused.
4. The gyro bias, measured over 1 s with the robot still (it waits up to 10 s
   for a still robot); refused above 0.02 rad/s.
5. A 1 s ramp from the measured pose to the stand pose. Its first frame arms.

Then it sends the latest joint targets with every state frame from the board
(200 Hz), with a 2000 mA current cap.

## Give the driver real-time priority

On a busy Raspberry Pi a late frame can trip the board's 100 ms watchdog.
`rt_priority` (1-99) runs the driver's link, state and control threads under
`SCHED_FIFO`. Your user account needs an rtprio limit for it (the bringup package's
`scripts/install_robot.sh` sets one; log in again afterwards). Without it the
driver warns and runs at normal priority.

The joint states and the IMU are published from a child process
(`state_publisher.py`), so a publish that blocks in the middleware cannot hold
up the control loop.

## Understand the topics

| Topic | Type | Direction | Notes |
| --- | --- | --- | --- |
| `/joint_states` | `sensor_msgs/JointState` | published | Every state frame (200 Hz), URDF joint names and radians. |
| `/imu/data` | `sensor_msgs/Imu` | published | 100 Hz, frame `imu_link`: orientation, gyro without its bias, accelerometer. |
| `/joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | subscribed | Joint targets: the first point, by joint name. |
| `/locomotion/state` | `std_msgs/String` | subscribed | `getting_up` or `fallen` turns the firmware's get-up mode on. |
| `/estop` | `std_msgs/Bool` | subscribed | `true`: servos off now, for the rest of the driver's life. |
| `~/stop` | `std_srvs/Trigger` | service | Ramp to the stand pose, hold, then disarm. |
| `~/release` | `std_srvs/Trigger` | service | Session style: stop the keepalive, so the board stands the robot up about 2 s later. |
| `~/arm` | `std_srvs/Trigger` | service | Only with `arm_on_request:=true`: arm now. The log says `driver up` or `not armed`. |

`/estop` is taken by a second node, `mp4_driver_estop`, with its own executor,
so it acts while `~/stop` is still running.

The IMU's orientation is the one the robot can estimate: roll and pitch from
the runner's complementary filter, yaw integrated from the gyro. It is the
same as the simulator's `imu_attitude:=filter`. Stamps are the wall clock at
the time each frame was received; the driver does not use simulation time.

Unknown joint names are ignored, and a joint missing from a message keeps its
last target. Each target is moved at most 20 degrees from the last one sent
and checked against the servos' track ends.

## Understand the stops

- Graceful (ramp to the stand pose, hold, disarm): `~/stop`, no joint targets
  for 0.5 s (10 s before the first one), no state frame from the board for
  80 ms, an invalid IMU frame or a non-finite target.
- Servos off at once: any of the above during a get-up, the firmware no longer
  armed, a target outside the track ends, a broken get-up rule, an error,
  `/estop`, or the file named by `estop_file`. Ctrl-C also turns the servos off.
- Temperature: any servo above `temp_limp_c` (80 degC) for 1 s, armed or
  holding its pose, turns the servos off. The firmware's own guard watches
  armed servos only.

After an e-stop on the session style the keepalive goes on, so the robot stays
limp until `~/release` or the driver exits; the board then stands it up.

## Understand the get-up

While `/locomotion/state` is `getting_up` or `fallen` and at most 0.1 s old,
every frame to the board carries the get-up flag, which lets the firmware run
the get-up with its walking current guard off. The state is held through a
gap of up to 0.5 s; a longer gap turns the servos off. The firmware must echo
the get-up mode within 0.2 s, and one get-up may last at most 20 s; otherwise
the servos are turned off.

If the probe before arming finds no get-up mode in the firmware, or the
firmware is the session style, the get-up is turned off: no frame carries the
flag, and a get-up request turns the servos off at once. `getup:=off` skips
the probe and turns the get-up off.

## Configure the node

| Parameter | Default | Use |
| --- | --- | --- |
| `port` | `/dev/ttyAMA0` | The servo board's serial port. |
| `baud` | `921600` | The link's baud rate. |
| `publish_only` | `true` | `true`: never arm and never send joint targets. |
| `arm_on_request` | `false` | `true`: start publish-only and offer `~/arm`. |
| `contract` | empty | Calibration contract file; empty: see `walker_policy_dir`. |
| `walker_policy_dir` | empty | The walker's policy folder; with `contract` empty, its `sku2_contract.json`. Both set and different: the node does not start. Neither: the SKU2 contract from `mp4_sim`. |
| `getup` | `auto` | `auto`: probe the firmware for the get-up mode; `off`: no get-up. |
| `clear` | `false` | `true`: clear any latched fault on the board before arming. |
| `rt_priority` | `0` | 1-99: `SCHED_FIFO` priority for the driver's threads. |
| `temp_limp_c` | `80.0` | Servo temperature that turns the servos off after 1 s; 0: off. |
| `servo_mode` | `pwm` | `pwm`: the gains the policies were identified with. `current`: the servo boards' current loop with the board firmware's walking preset (not checked in simulation). |
| `estop_file` | empty | A path: the servos are turned off as soon as that file exists, as with `/estop`, without ROS discovery. |

The contract's path and sha256 are logged at start.

## Run the tests

The tests run without ROS and without a robot, against two fake servo boards:
the streaming one in the tests of `mini_pupper_4_rl`, and
`test/fake_firmware_dev.py`, which adds the session rules to it. They need a
checkout of `mini_pupper_4_rl` at the commit the `mp4-rl` package was
installed from, numpy, pyserial and pytest:

```bash
git clone https://github.com/mangdangroboticsclub/mini_pupper_4_rl.git ~/mini_pupper_4_rl
git -C ~/mini_pupper_4_rl checkout 64021d25e2c31798e64d59916ecb94ed6aa60041
MP4_RL_REPO=~/mini_pupper_4_rl python3 -m pytest -q ~/ros2_ws/src/mini_pupper_4_driver/test
```

The fake boards run in real time in the test process; the suite takes about
three minutes. `DRIVER_SOAK_S` sets the length of the publish-only soak
against the session fake (15 s by default). Some tests check timing bounds (a
10 ms e-stop, rates), so a heavily loaded machine can fail them.

- `test/test_conversions.py`: joint, servo and board units, joint names, the
  attitude maths, with no port.
- `test/test_driver_fake.py`: the core against the streaming fake: refusals,
  streaming, stops, the get-up, the e-stop.
- `test/test_driver_session.py`: the core against the session fake: the
  firmware style, the keepalive, arming without dropping a standing robot,
  the e-stop and release, the contract.
- `test/test_present_retry.py`: reading the joints before arming.
- `test/test_state_publisher.py`: the child process that publishes the state.
- `test/test_node_stubbed.py`: the node's wiring, with stand-ins for rclpy and
  the message types.

The session fake follows the firmware's source; its timings (taking the
robot, answer delays) are assumptions.

## Package contents

- `mini_pupper_4_driver/core.py`: the driver without ROS: the link, the
  firmware style and the keepalive, arming, streaming, stops and the get-up
  flag.
- `mini_pupper_4_driver/driver_node.py`: the `driver` node.
- `mini_pupper_4_driver/state_publisher.py`: the child process that publishes
  `/joint_states` and `/imu/data`.
- `test/`: the tests and the session fake board.

See [PROVENANCE.md](PROVENANCE.md) for source attribution.
