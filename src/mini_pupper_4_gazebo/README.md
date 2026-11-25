# Mini Pupper 4+ in Gazebo

Launches the finalized SKU2 model in Gazebo Harmonic. Gazebo starts **paused** by
default so the uncontrolled robot does not fall before a controller is attached.
The included `mini_pupper_4.sdf` world provides a ground plane, lighting, and
physics.

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_gazebo gazebo.launch.py
```

To start physics immediately:

```bash
ros2 launch mini_pupper_4_gazebo gazebo.launch.py run_immediately:=true
```

To open RViz2 beside Gazebo, add `rviz:=true`. The simulation publishes `/clock`
and `/joint_states`; `robot_state_publisher` publishes `/robot_description` and
TF. This milestone provides visualization and joint-state integration only. It
does not claim stable dynamics or include torque/position controllers.

The finalized URDF is included through a small xacro wrapper that adds Gazebo's
joint-state publisher plugin. Source meshes and the calibrated description are
not modified.
