# Provenance

The LD06 configuration and measured Mini Pupper 4 mounting transform were
adapted from `../ros2jazzympv2` (Mini Pupper 2/4 ROS 2 reference workspace):

- `mini_pupper_driver/launch/lidar_ld06.launch.py`
- `mini_pupper_slam/config/slam_toolbox_room.yaml`
- `mini_pupper_navigation/param/mp4_room.yaml`
- `mini_pupper_description/urdf/mini_pupper_mp4/mini_pupper_description.urdf.xacro`

The Nav2 configuration retains the reference package's proven maze/room motion,
costmap, recovery, velocity smoothing, and collision-monitor values. Its final
velocity output was changed to `cmd_vel` for the Gazebo Stanford controller.

The driver is the separately imported `ldlidar_stl_ros2` package from
https://github.com/mangdangroboticsclub/ldlidar_stl_ros2, commit
`9c1aefced516f03933d656e6f42dc5515aaf72d7`.

`rviz/maze.rviz` is based on the Jazzy Nav2 default view installed by
`nav2_bringup`, with unrelated sensor displays and initial-pose tooling removed
and Mini Pupper model/TF displays added.
