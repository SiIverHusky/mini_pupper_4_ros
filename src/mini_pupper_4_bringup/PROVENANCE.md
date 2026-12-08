# Provenance

The launch files, the Python modules, the scripts and `config/ekf.yaml` in
this package are new workshop code under the Apache-2.0 license in `LICENSE`.
The robot's Nav2 files `config/nav2_*_robot*.yaml` are
`mini_pupper_4_mujoco`'s Nav2 parameters files with the changes listed at the
top of each. `config/slam_robot.yaml` is `mini_pupper_4_navigation`'s
`config/slam_toolbox.yaml` with the changes listed at the top of the file.
`config/stack.rviz` is `config/robot.rviz` (its displays are those of
`mini_pupper_4_navigation`'s `rviz/maze.rviz`) with a 3D view, a display for
the raw scan, fewer panels and tools, the TF display limited to five frames,
the scan in one colour and a smaller grid.

They start nodes and use configuration files from other packages, which are
not copied here:

- `mini_pupper_4_mujoco`: the simulator, the scan leveller, the URDF, the
  Nav2 parameters files for simulation and the behaviour trees;
- `mini_pupper_4_nav_plugins`: the robot Nav2 files' progress checker;
- `mini_pupper_4_rl_walker` and `mini_pupper_4_control`: the gaits;
- `mini_pupper_4_driver` and `ldlidar_stl_ros2`: the robot's driver and LiDAR;
- `mini_pupper_4_navigation`: SLAM Toolbox's launch file;
- Nav2's `nav2_bringup` and `robot_localization` (Apache-2.0 and BSD-3-Clause).

The gait limits in `odometry_node.py` are those of the RL walker
(`mini_pupper_4_rl_walker`) and the Stanford controller
(`mini_pupper_4_control`).
In simulation, the odometry layer starts the EKF at the spawn pose from
`mini_pupper_4_mujoco`'s `course.get_start`.

`scripts/calibrate_robot.py` makes a robot's calibration file with the logic
of `tools/make_contract.py` from
[mini_pupper_4_rl](https://github.com/mangdangroboticsclub/mini_pupper_4_rl)
at commit `64021d25e2c31798e64d59916ecb94ed6aa60041` (Apache-2.0), adapted
(that tool is not in the `mp4_rl` Python package), and copies the offset
formulas of that commit's `mp4_rl.deploy.mp4link`. `calibrate_robot.sh` runs
the installed `mp4_rl` package's `mp4link`, `common.export` and
`deploy.runner`, and re-exports its released walker and get-up policies.
