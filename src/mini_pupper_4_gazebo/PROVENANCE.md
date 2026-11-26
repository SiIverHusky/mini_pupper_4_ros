# Gazebo integration provenance

The model comes from `mini_pupper_4_description`; see that package's
`PROVENANCE.md` for upstream sim repository and commit details.

This package adds ROS 2 Jazzy/Gazebo Harmonic launch integration, a workshop
world with physics and a ground plane, and an xacro wrapper containing
`gz-sim-joint-state-publisher-system`. The finalized URDF and meshes remain in
`mini_pupper_4_description`.

`meshes/obstacle_course_c.stl` is an unmodified copy of the user-supplied
`/home/hharis/Downloads/Obstacle Course C.stl`. Its coordinates are interpreted
as millimetres and scaled by `0.001` in `worlds/maze.sdf`. The model pose
`-0.725 0.35 0` centers the resulting 1.5 m by 0.75 m course in the world.
