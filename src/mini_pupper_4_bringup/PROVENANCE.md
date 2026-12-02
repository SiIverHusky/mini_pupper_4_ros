# Provenance

The launch files, the Python modules, the scripts and `config/ekf.yaml` in
this package are new workshop code under the Apache-2.0 license in `LICENSE`.
The robot's Nav2 files `config/nav2_*_robot*.yaml` are
`mini_pupper_4_mujoco`'s Nav2 parameters files with the changes listed at the
top of each, and `config/slam_robot.yaml` is its `config/slam_maze.yaml` with
one value changed, noted at the top of the file.

They start nodes and use configuration files from other packages, which are
not copied here:

- `mini_pupper_4_mujoco`: the simulator, the scan leveller, the URDF, the
  Nav2 parameters files for simulation, the behaviour trees and the SLAM
  settings for narrow passages;
- `mini_pupper_4_rl_walker` and `mini_pupper_4_control`: the gaits;
- `mini_pupper_4_driver` and `ldlidar_stl_ros2`: the robot's driver and LiDAR;
- `mini_pupper_4_navigation`: SLAM Toolbox's launch file and parameters, and
  the RViz2 configuration;
- Nav2's `nav2_bringup` and `robot_localization` (Apache-2.0 and BSD-3-Clause).

The gait limits in `odometry_node.py` are those of the RL walker
(`mini_pupper_4_rl_walker`) and the Stanford controller
(`mini_pupper_4_control`).
In simulation, the odometry layer starts the EKF at the spawn pose from
`mini_pupper_4_mujoco`'s `course.get_start`.
