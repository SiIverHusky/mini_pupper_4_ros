# mini_pupper_4_driver

Use this package on the robot's Raspberry Pi to run the Mini Pupper 4 SKU2
with the same ROS topics as the MuJoCo simulator in `mini_pupper_4_mujoco`.
The `driver` node talks to the ESP32 servo board over the robot runner's link
from [mini_pupper_4_rl](https://github.com/mangdangroboticsclub/mini_pupper_4_rl):
it publishes the joint angles and the IMU, and sends the locomotion node's
joint targets to the servos. The link, the checks before arming, the gyro bias,
the stand ramp, the safe stop and the firmware watch are the runner's own code,
imported from the `mp4_rl` Python package.

So far the driver has been tested only against the fake servo board of
`mini_pupper_4_rl`'s tests, not on a robot. Start it publish-only first, with
the robot on a stand.

## Prerequisites

Install `mp4-sim` and `mp4-rl` as described in the
[mini_pupper_4_mujoco README](../mini_pupper_4_mujoco/README.md#prerequisites),
and `pyserial` (`sudo apt install python3-serial`). The driver needs neither
MuJoCo nor a GPU.

The servo board's firmware must speak the runner's link protocol on the Pi's
serial port (`/dev/ttyAMA0` at 921600 baud by default). The get-up also needs
firmware with the get-up mode; without it the driver turns the get-up off (see
below).

## Start the driver

Publish only: the driver reads the board and never arms the servos:

```bash
ros2 run mini_pupper_4_driver driver --ros-args -p publish_only:=true
```

Drive the servos from the locomotion node:

```bash
ros2 run mini_pupper_4_driver driver --ros-args -p publish_only:=false
```

`mini_pupper_4_bringup`'s `robot.launch.py` starts the driver together with
the LD06 LiDAR.

With `publish_only:=false` the driver arms in this order and refuses to arm,
publishing only, if a step fails:

1. It probes the firmware for the get-up mode with one disarmed frame.
2. The runner's preflight: no latched fault, the range flag, a valid IMU, the
   servo gains written and read back, the servo offsets within 1 degree of the
   calibration contract.
3. The gyro bias, measured over 1 s with the robot still; refused above
   0.02 rad/s.
4. A 1 s ramp from the measured pose to the stand pose. Its first frame arms.

Then it sends the latest joint targets with every state frame from the board
(200 Hz), with a 2000 mA current cap.

## Understand the topics

| Topic | Type | Direction | Notes |
| --- | --- | --- | --- |
| `/joint_states` | `sensor_msgs/JointState` | published | Every state frame (200 Hz), URDF joint names and radians. |
| `/imu/data` | `sensor_msgs/Imu` | published | 100 Hz, frame `imu_link`: orientation, gyro without its bias, accelerometer. |
| `/joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | subscribed | Joint targets: the first point, by joint name. |
| `/locomotion/state` | `std_msgs/String` | subscribed | `getting_up` or `fallen` turns the firmware's get-up mode on. |
| `/estop` | `std_msgs/Bool` | subscribed | `true`: servos off now. |
| `~/stop` | `std_srvs/Trigger` | service | Ramp to the stand pose, hold, then disarm. |

The IMU's orientation is the one the robot can estimate: roll and pitch from
the runner's complementary filter, yaw integrated from the gyro. It is the
same as the simulator's `imu_attitude:=filter`. Stamps are the wall clock at
the time each frame was received; the driver does not use simulation time.

Unknown joint names are ignored, and a joint missing from a message keeps its
last target. Each target is moved at most 20 degrees from the last one sent
and checked against the servos' track ends.

## Understand the stops

- Graceful (ramp to the stand pose, hold, disarm): `~/stop`, no joint targets
  for 0.5 s (10 s before the first one), a gap of 25 ms in the board's state
  frames, an invalid IMU frame or a non-finite target.
- Servos off at once: any of the above during a get-up, the firmware no longer
  armed, a target outside the track ends, a broken get-up rule, an error, or
  `/estop`. Ctrl-C also turns the servos off.

## Understand the get-up

While `/locomotion/state` is `getting_up` or `fallen` and at most 0.1 s old,
every frame to the board carries the get-up flag, which lets the firmware run
the get-up with its walking current guard off. The state is held through a
gap of up to 0.5 s; a longer gap turns the servos off. The firmware must echo
the get-up mode within 0.2 s, and one get-up may last at most 20 s; otherwise
the servos are turned off.

If the probe before arming finds no get-up mode in the firmware, the get-up
is turned off: no frame carries the flag, and a get-up request turns the
servos off at once. `getup:=off` skips the probe and turns the get-up off.

## Configure the node

| Parameter | Default | Use |
| --- | --- | --- |
| `port` | `/dev/ttyAMA0` | The servo board's serial port. |
| `baud` | `921600` | The link's baud rate. |
| `publish_only` | `true` | `true`: never arm and never send joint targets. |
| `contract` | empty | Calibration contract file; empty: the SKU2 contract from `mp4_sim`. |
| `getup` | `auto` | `auto`: probe the firmware for the get-up mode; `off`: no get-up. |
| `clear` | `false` | Clear a latched fault on the board before arming instead of refusing. |

## Run the tests

The tests run without ROS and without a robot, against the fake servo board in
the tests of `mini_pupper_4_rl`. They need a checkout of that repository at
the commit the `mp4-rl` package was installed from, numpy, pyserial and
pytest:

```bash
git clone https://github.com/mangdangroboticsclub/mini_pupper_4_rl.git ~/mini_pupper_4_rl
git -C ~/mini_pupper_4_rl checkout 64021d25e2c31798e64d59916ecb94ed6aa60041
MP4_RL_REPO=~/mini_pupper_4_rl python3 -m pytest -q ~/ros2_ws/src/mini_pupper_4_driver/test
```

The fake board runs in real time in the test process; the suite takes about
75 seconds. Some tests check timing bounds (a 10 ms e-stop, rates), so a
heavily loaded machine can fail them.

- `test/test_conversions.py`: joint, servo and board units, joint names, the
  attitude maths, with no port.
- `test/test_driver_fake.py`: the core against the fake board: refusals,
  streaming, stops, the get-up, the e-stop.
- `test/test_node_stubbed.py`: the node's wiring, with stand-ins for rclpy and
  the message types.

## Package contents

- `mini_pupper_4_driver/core.py`: the driver without ROS: the link, arming,
  streaming, stops and the get-up flag.
- `mini_pupper_4_driver/driver_node.py`: the `driver` node.
- `test/`: the tests.

See [PROVENANCE.md](PROVENANCE.md) for source attribution.
