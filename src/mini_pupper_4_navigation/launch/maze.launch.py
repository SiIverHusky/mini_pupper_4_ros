#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    navigation_share = FindPackageShare("mini_pupper_4_navigation")
    gazebo_share = FindPackageShare("mini_pupper_4_gazebo")
    rviz_display = LaunchConfiguration("rviz_display")

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument(
            "rviz_display", default_value=EnvironmentVariable("RVIZ_DISPLAY", default_value=":100")
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("mini_pupper_4_control"), "launch", "stanford.launch.py"
            ])),
            launch_arguments={
                "world": PathJoinSubstitution([gazebo_share, "worlds", "maze.sdf"]),
                "world_name": "mini_pupper_4_maze",
                "spawn_x": "-0.55",
                "spawn_y": "0.0",
                "spawn_yaw": "0.0",
                "lidar": "true",
                "odometry": "true",
                "run_immediately": "true",
                "headless": LaunchConfiguration("headless"),
                "rviz": "false",
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([navigation_share, "launch", "navigation.launch.py"])
            ),
            launch_arguments={
                "start_lidar": "false",
                "use_sim_time": "true",
                "rviz": "true",
                "rviz_display": rviz_display,
            }.items(),
        ),
    ])
