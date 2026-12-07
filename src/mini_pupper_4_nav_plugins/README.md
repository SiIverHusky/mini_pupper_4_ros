# mini_pupper_4_nav_plugins

Nav2 plugins for the Mini Pupper 4.

## MapProgressChecker

`mini_pupper_4_nav_plugins::MapProgressChecker` is Nav2's
`SimpleProgressChecker` measured on the robot's pose in the map frame (SLAM),
looked up from TF, instead of the pose the controller server passes in. The
controller server passes the local costmap's pose, which is in `odom`. A legged
robot's odometry integrates the walk it was commanded, so a robot walking in
place or held by an obstacle keeps moving in `odom` and never fails the simple
check; its pose on the SLAM map stays put, so this check fails and Nav2's
recoveries run.

```yaml
controller_server:
  ros__parameters:
    progress_checker_plugins: ["progress_checker"]
    progress_checker:
      plugin: mini_pupper_4_nav_plugins::MapProgressChecker
      required_movement_radius: 0.10
      movement_time_allowance: 8.0
```

Parameters, besides the simple checker's `required_movement_radius` and
`movement_time_allowance`:

| Parameter | Default | Meaning |
| --- | --- | --- |
| `global_frame` | `map` | the frame the pose is measured in |
| `robot_base_frame` | `base_link` | the robot's frame |
| `max_pose_age` | `2.0` | seconds; an older pose is not used |

If the transform cannot be looked up, or the pose is older than
`max_pose_age`, the check passes and restarts its time allowance, and says so
in the log at most every 5 s. A pose that is frozen would otherwise look like a
robot that doesn't move.

The robot's Nav2 files in `mini_pupper_4_bringup/config` and the simulation's
Nav2 file for the RL walker use it.

## Build

```bash
colcon build --packages-select mini_pupper_4_nav_plugins
```

It needs Nav2's development headers (`nav2_core`, `nav2_controller`,
`nav2_util`), which the Jazzy Nav2 packages install.
