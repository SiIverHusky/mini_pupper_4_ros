# Mini Pupper 4+ description

Finalized SKU2 (Mini Pupper 4+) URDF and visual/collision meshes for ROS 2 Jazzy.
The source geometry and calibrated standing pose are unchanged; only ROS package
mesh URIs were adapted.

## Visualize

```bash
build_ws
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_description visualization.launch.py rviz:=true
```

Omit `rviz:=true` when using Foxglove or another external visualizer.

This publishes:

- `/robot_description` (`std_msgs/msg/String`, transient local)
- `/joint_states` (`sensor_msgs/msg/JointState`) in the calibrated standing pose
- `/tf` transforms for all 13 links

To use joint states from a controller or robot driver instead:

```bash
ros2 launch mini_pupper_4_description visualization.launch.py \
  publish_joint_states:=false
```

In Foxglove, add a **3D** panel, select `base_link` as the reference frame, and
enable `/robot_description` under **Topics**. Keep `/tf` enabled. With RViz2,
use the installed preconfigured view automatically opened by `rviz:=true`.

The source URDF models the body and 12 leg joints. Optional accessories shown in
the MuJoCo model are not added to this finalized URDF.
