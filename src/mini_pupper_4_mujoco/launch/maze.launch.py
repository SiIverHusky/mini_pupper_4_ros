# SPDX-License-Identifier: Apache-2.0
"""The maze in MuJoCo with the RL walker or the Stanford gait and, optionally, SLAM Toolbox and Nav2.

    ros2 launch mini_pupper_4_mujoco maze.launch.py locomotion:=rl nav:=true
    ros2 launch mini_pupper_4_mujoco maze.launch.py locomotion:=stanford nav:=true
    ros2 launch mini_pupper_4_mujoco maze.launch.py locomotion:=rl nav:=true odom:=fused imu_attitude:=filter
    ros2 launch mini_pupper_4_mujoco maze.launch.py layout:=u_maze spawn:=down nav:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def behavior_footprint_layer(context):
    """The back-up's own footprint, when the Nav2 file's behaviour server reads it (mini_pupper_4_bringup)."""
    if LaunchConfiguration("nav").perform(context).lower() != "true":
        return []
    from mini_pupper_4_bringup.behavior_footprint import used_by
    if not used_by(LaunchConfiguration("nav_params").perform(context)):
        return []
    return [Node(package="mini_pupper_4_bringup", executable="behavior_footprint", output="screen",
                 parameters=[{"use_sim_time": True}])]


def generate_launch_description():
    lc = LaunchConfiguration
    share = FindPackageShare("mini_pupper_4_mujoco")
    description = ParameterValue(Command(["xacro ", PathJoinSubstitution([share, "urdf", "mini_pupper_4.urdf.xacro"])]),
                                 value_type=str)
    # The Nav2 parameters follow the locomotion unless nav_params is given.
    default_nav_params = PathJoinSubstitution([share, "config", PythonExpression(
        ["'nav2_stanford.yaml' if '", lc("locomotion"), "' == 'stanford' else 'nav2_rl_walker.yaml'"])])
    # The RL walker's Nav2 settings go with the robot's SLAM settings for narrow passages; the Stanford gait keeps the
    # defaults.
    default_slam_params = PythonExpression(
        ["'", PathJoinSubstitution([FindPackageShare("mini_pupper_4_navigation"), "config", "slam_toolbox.yaml"]),
         "' if '", lc("locomotion"), "' == 'stanford' else '",
         PathJoinSubstitution([FindPackageShare("mini_pupper_4_bringup"), "config", "slam_robot.yaml"]), "'"])
    return LaunchDescription([
        DeclareLaunchArgument("locomotion", default_value="rl", description="rl (the RL walker) or stanford"),
        DeclareLaunchArgument("layout", default_value="maze",
                              description="maze, or maze_steps (no ridge or mound), maze_stairs, maze_stairs3, "
                                          "maze_pillar_a/b/c (a staircase, in a room), or a flat layout of walls "
                                          "only: maze_walls, u_maze, grid35, grid30 (see LAYOUTS in course.py)"),
        DeclareLaunchArgument("spawn", default_value="left_top",
                              description="start pose, one of the layout's starts. The maze's: left_top, left_bottom, "
                                          "left_bottom_north, maze_launch, or wall_nose, wall_side, wall_mid, "
                                          "wall_lower (touching a wall); see STARTS and LAYOUTS in course.py"),
        DeclareLaunchArgument("spawn_pose", default_value="",
                              description="empty: start standing; left, right, back, nose or midfall: start lying "
                                          "(see FALLEN_POSES in sim.py), to test the RL walker's get-up"),
        DeclareLaunchArgument("odom", default_value="ground_truth",
                              description="ground_truth: odom -> base_link is the simulator's true pose; fused: leg "
                                          "odometry and the gyro in an EKF, as on the robot (from "
                                          "mini_pupper_4_bringup); any other value publishes no odom -> base_link"),
        DeclareLaunchArgument("odom_scale", default_value="",
                              description="with odom:=fused, achieved / commanded speed of the gait (empty: the "
                                          "value measured in simulation)"),
        DeclareLaunchArgument("imu_attitude", default_value="simulator",
                              description="simulator: the IMU's true orientation; filter: the orientation the robot "
                                          "can estimate (complementary filter for roll and pitch, gyro yaw)"),
        DeclareLaunchArgument("gyro_bias", default_value="[0.0, 0.0, 0.0]",
                              description="with imu_attitude:=filter, a constant gyro bias in rad/s (x, y, z)"),
        DeclareLaunchArgument("gyro_noise", default_value="0.0",
                              description="with imu_attitude:=filter, gyro white noise in rad/s (one sigma)"),
        DeclareLaunchArgument("seed", default_value="0", description="the simulator's noise seed (lidar, gyro)"),
        DeclareLaunchArgument("servo_kp_scale", default_value="1.0",
                              description="the servos' position gain times this (0.5: softer than identified)"),
        DeclareLaunchArgument("turn_wz", default_value="1.0",
                              description="the slowest turn on the spot (rad/s) the RL walker sends (0: as commanded)"),
        DeclareLaunchArgument("climb_vx", default_value="0.0",
                              description="forward speed (m/s) the RL walker keeps while tilted on an obstacle (0: off)"),
        DeclareLaunchArgument("burst_vx", default_value="0.0",
                              description="forward speed (m/s) the RL walker sends for 3 s at a reported stall (0: off)"),
        DeclareLaunchArgument("stall", default_value="off",
                              description="with odom:=fused: off, log or on (notice a walker walking in place; on: "
                                          "Nav2 then backs up and tries again)"),
        DeclareLaunchArgument("nav", default_value="false", description="start SLAM Toolbox and Nav2"),
        DeclareLaunchArgument("nav_params", default_value=default_nav_params,
                              description="Nav2 parameters file (default: config/nav2_rl_walker.yaml for rl, "
                                          "config/nav2_stanford.yaml for stanford)"),
        DeclareLaunchArgument("slam_params", default_value=default_slam_params,
                              description="SLAM Toolbox parameters file (default: mini_pupper_4_bringup's "
                                          "config/slam_robot.yaml for rl, "
                                          "mini_pupper_4_navigation's slam_toolbox.yaml for stanford)"),
        DeclareLaunchArgument("rviz", default_value="false", description="start RViz2 (with nav:=true)"),
        DeclareLaunchArgument("real_time_factor", default_value="1.0",
                              description="target ratio of simulated to wall-clock time"),
        DeclareLaunchArgument("record", default_value="",
                              description="save the robot's state to this .npz path, for render_run"),
        DeclareLaunchArgument("lidar_min", default_value="0.02",
                              description="minimum range of the simulated lidar (m); the LD06 driver publishes from 0.02"),
        Node(package="mini_pupper_4_mujoco", executable="bridge", output="screen",
             parameters=[{"spawn": lc("spawn"), "layout": ParameterValue(lc("layout"), value_type=str),
                          "seed": ParameterValue(lc("seed"), value_type=int),
                          "servo_kp_scale": ParameterValue(lc("servo_kp_scale"), value_type=float),
                          "real_time_factor": ParameterValue(lc("real_time_factor"), value_type=float),
                          "record": lc("record"), "spawn_pose": lc("spawn_pose"),
                          "lidar_range_min": ParameterValue(lc("lidar_min"), value_type=float),
                          "imu_attitude": lc("imu_attitude"), "gyro_bias": lc("gyro_bias"),
                          "gyro_noise": ParameterValue(lc("gyro_noise"), value_type=float),
                          "ground_truth_tf": ParameterValue(PythonExpression(["'", lc("odom"), "' == 'ground_truth'"]), value_type=bool)}]),
        Node(package="mini_pupper_4_mujoco", executable="scan_tilt_filter", output="screen",
             parameters=[{"use_sim_time": True}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": description, "use_sim_time": True}]),
        Node(package="mini_pupper_4_rl_walker", executable="walker", output="screen",
             parameters=[{"use_sim_time": True, "turn_wz": ParameterValue(lc("turn_wz"), value_type=float),
                          "climb_vx": ParameterValue(lc("climb_vx"), value_type=float),
                          "burst_vx": ParameterValue(lc("burst_vx"), value_type=float)}],
             condition=LaunchConfigurationEquals("locomotion", "rl")),
        Node(package="mini_pupper_4_control", executable="stanford_locomotion", output="screen",
             parameters=[{"use_sim_time": True}], condition=LaunchConfigurationEquals("locomotion", "stanford")),
        # Fused odometry is the stack's odometry layer; the EKF starts at the spawn pose, so the map lines up with the maze.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare("mini_pupper_4_bringup"), "launch", "odometry.launch.py"])),
            launch_arguments={"gait": PythonExpression(["'classic' if '", lc("locomotion"), "' == 'stanford' else 'rl'"]),
                              "spawn": lc("spawn"), "layout": lc("layout"), "scale": lc("odom_scale"),
                              "stall": lc("stall")}.items(),
            condition=LaunchConfigurationEquals("odom", "fused")),
        OpaqueFunction(function=behavior_footprint_layer),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare("mini_pupper_4_navigation"), "launch", "navigation.launch.py"])),
            launch_arguments={"start_lidar": "false", "use_sim_time": "true", "rviz": lc("rviz"),
                              "params_file": lc("nav_params"), "slam_params_file": lc("slam_params")}.items(),
            condition=IfCondition(lc("nav"))),
    ])
