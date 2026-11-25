#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gazebo_share = FindPackageShare("mini_pupper_4_gazebo")
    gazebo_launch = PathJoinSubstitution(
        [gazebo_share, "launch", "gazebo.launch.py"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "run_immediately",
                default_value="true",
                description="Run physics immediately so ros2_control can activate (required while paused).",
            ),
            DeclareLaunchArgument(
                "rviz", default_value="false", description="Open RViz2 beside Gazebo."
            ),
            DeclareLaunchArgument(
                "headless", default_value="false", description="Run Gazebo without its GUI."
            ),
            DeclareLaunchArgument(
                "rviz_display",
                default_value=EnvironmentVariable("RVIZ_DISPLAY", default_value=":100"),
                description="X display for the separate RViz2 noVNC desktop.",
            ),
            DeclareLaunchArgument(
                "world",
                default_value=PathJoinSubstitution(
                    [gazebo_share, "worlds", "mini_pupper_4.sdf"]
                ),
                description="Gazebo world path.",
            ),
            DeclareLaunchArgument(
                "world_name", default_value="mini_pupper_4", description="Gazebo world name."
            ),
            DeclareLaunchArgument(
                "lidar", default_value="false", description="Enable the simulated LD06."
            ),
            DeclareLaunchArgument(
                "odometry", default_value="false", description="Enable Gazebo odometry."
            ),
            DeclareLaunchArgument("spawn_x", default_value="0.0"),
            DeclareLaunchArgument("spawn_y", default_value="0.0"),
            DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gazebo_launch),
                launch_arguments={
                    "controllers": "true",
                    "run_immediately": LaunchConfiguration("run_immediately"),
                    "rviz": LaunchConfiguration("rviz"),
                    "headless": LaunchConfiguration("headless"),
                    "rviz_display": LaunchConfiguration("rviz_display"),
                    "world": LaunchConfiguration("world"),
                    "world_name": LaunchConfiguration("world_name"),
                    "lidar": LaunchConfiguration("lidar"),
                    "odometry": LaunchConfiguration("odometry"),
                    "spawn_x": LaunchConfiguration("spawn_x"),
                    "spawn_y": LaunchConfiguration("spawn_y"),
                    "spawn_yaw": LaunchConfiguration("spawn_yaw"),
                }.items(),
            ),
            Node(
                package="mini_pupper_4_control",
                executable="stanford_locomotion",
                parameters=[{"use_sim_time": True}],
                output="screen",
            ),
        ]
    )
