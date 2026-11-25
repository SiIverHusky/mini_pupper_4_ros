# Stanford locomotion

Runs the official Mini Pupper firmware's classical Stanford trot in Gazebo
Harmonic through `ros2_control`. This is not the PPO policy runner.

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_control stanford.launch.py rviz:=true
```

Gazebo starts physics immediately so `ros2_control` can activate. Gazebo uses
noVNC port `6080`; RViz2 uses its independent desktop on port `6082`. Command the
robot from another sourced terminal after both controllers report active:

```bash
# Forward at 0.08 m/s; Ctrl-C stops publishing and the timeout returns to stand
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.08}, angular: {z: 0.0}}"

# Stop walking (zero velocity steps in place until the command timeout)
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}"
```

The command supports forward/backward `linear.x`, lateral `linear.y`, and yaw
`angular.z`. Limits are ±0.2 m/s and ±2 rad/s. Repeat velocity messages at
least every 0.5 seconds for continuous motion. After the timeout, the controller
returns to the calibrated stand.

The gait ticks at 15 ms (24 ticks per cycle), with a 70 mm body height and
20 mm swing clearance. The unchanged firmware sources and license are under
`vendor/` and `licenses/`; see `PROVENANCE.md`.

This controller targets **Gazebo only**. Do not connect its trajectory output
to real robot actuators without a separate hardware safety review. The gait is
open-loop: it has no IMU stabilization, fall recovery, or odometry feedback.
Keep physics running during startup: `ros2_control` uses simulation time and
cannot finish controller activation while Gazebo is paused.
