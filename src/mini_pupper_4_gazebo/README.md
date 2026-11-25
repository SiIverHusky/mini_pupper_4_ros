# Mini Pupper 4+ in Gazebo

Launches the finalized SKU2 model in Gazebo Harmonic. Gazebo starts **paused** by
default so the robot can be inspected before physics starts. The included
`mini_pupper_4.sdf` world provides a ground plane, lighting, and physics.

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_gazebo gazebo.launch.py
```

To start physics immediately or open RViz2 in its separate noVNC desktop
(<http://localhost:6082/vnc.html?autoconnect=true&resize=scale>):

```bash
ros2 launch mini_pupper_4_gazebo gazebo.launch.py run_immediately:=true rviz:=true
```

The default launch publishes `/clock` and `/joint_states` through Gazebo's
joint-state plugin. `robot_state_publisher` publishes `/robot_description` and
TF. The finalized URDF is included through an additive xacro wrapper; source
meshes and calibrated geometry are not modified.

## Position control

Enable `gz_ros2_control`, a joint-state broadcaster, and a 12-joint position
trajectory controller:

```bash
ros2 launch mini_pupper_4_gazebo gazebo.launch.py controllers:=true run_immediately:=true
```

`config/controllers.yaml` defines the controller interfaces. The hardware
plugin uses a proportional position-to-velocity gain of 0.5. The separate
`mini_pupper_4_control` package supplies the calibrated Stanford trot:

```bash
ros2 launch mini_pupper_4_control stanford.launch.py rviz:=true
```

The Stanford launch enables `controllers:=true` automatically. See its README
for `/cmd_vel` examples and safety limits.

## LiDAR and odometry

The Stanford controller launch accepts `lidar:=true odometry:=true`. The
simulated LD06 publishes `/scan`; ground-truth Gazebo odometry publishes `/odom`
and `odom -> base_link`. These are disabled by default.

For a ready-to-run maze workshop with SLAM Toolbox and Nav2:

```bash
ros2 launch mini_pupper_4_navigation maze.launch.py
```

See `mini_pupper_4_navigation` for physical LD06 setup.

**Limitations:** this package does not provide a PPO runner or real motor
control. Gazebo and RViz2 visualize robot state.
