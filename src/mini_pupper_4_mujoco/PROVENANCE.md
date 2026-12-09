# Provenance

The Python modules and the launch file in this package are new workshop
code under the Apache-2.0 license in `LICENSE`. They use the following sources.

## Robot and servo model

The MuJoCo robot model of the SKU2, the fitted MD-300 servo model, the servo
calibration contract and the measured data behind them come from
[mini_pupper_4_sim](https://github.com/mangdangroboticsclub/mini_pupper_4_sim)
at tag `v0.2.0` (Apache-2.0). They are not copied into this package: `sim.py`
loads them from the installed `mp4_sim` Python package. The model is built the
same way as in `play.py` of the
[Mini Pupper RL tutorial](https://github.com/ugsfume/mini-pupper-rl-tutorial).

`urdf/mini_pupper_4.urdf.xacro` includes the unchanged
`mini_pupper_4_description/urdf/sku_2_urdf_fixed.urdf` and adds `lidar_link`,
`imu_link` and the visual-only `display_*_link` and `pi_*_link`. The LiDAR
position and the IMU frame match the `mini_pupper_4_sim` SKU2 model. The
display and the Raspberry Pi are that model's `acc_display_*` and `acc_pi_*`
visual geoms (`src/mp4_sim/robot/assets/sku_2/pupper.xml` at tag `v0.2.0`):
the same poses and colours, one link per mesh, with the meshes in
`mini_pupper_4_description/meshes/parts/`. `display_face_link` is the same
model's `base_screen_face` geom with its `screen_face` texture, as a Collada
mesh (see `mini_pupper_4_description/PROVENANCE.md`).

## RL walker

The walking policy and its observation and action code come from
[mini_pupper_4_rl](https://github.com/mangdangroboticsclub/mini_pupper_4_rl)
at commit `64021d25e2c31798e64d59916ecb94ed6aa60041` (Apache-2.0): the policy
file through `mini_pupper_4_policies`, the code through the installed `mp4_rl`
Python package. See `mini_pupper_4_rl_walker/PROVENANCE.md`.

## Maze geometry

`course.py` builds the maze from measurements of this repository's course mesh,
`mini_pupper_4_gazebo/meshes/obstacle_course_c.stl`, placed as
`mini_pupper_4_gazebo/worlds/maze.sdf` places it. The mesh itself is not
copied.

## Nav2 configuration

`config/nav2_rl_walker.yaml` and `config/nav2_stanford.yaml` are based on
`mini_pupper_4_navigation/config/nav2.yaml` in this repository. Changed values
are commented in each file.

`config/navigate_to_pose.xml`, `config/navigate_to_pose_fast.xml` and
`config/navigate_through_poses.xml` are
adapted from Nav2's (Jazzy) `navigate_to_pose_w_replanning_and_recovery.xml`
and `navigate_through_poses_w_replanning_and_recovery.xml` in the
`nav2_bt_navigator` package (Apache-2.0). The changes are listed at the top of
each file.

With `imu_attitude:=filter`, the bridge estimates the attitude with
`GravityFilter` from `mp4_rl.deploy.runner.estimators` (mini_pupper_4_rl
`64021d2`, Apache-2.0), imported, not copied. The get-up's contact settings in
`sim.py` come from `mp4_sim.envs.contact` (mini_pupper_4_sim `v0.2.0`,
Apache-2.0).
