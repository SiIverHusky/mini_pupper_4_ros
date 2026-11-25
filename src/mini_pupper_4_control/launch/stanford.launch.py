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
    gazebo_launch = PathJoinSubstitution(
        [FindPackageShare("mini_pupper_4_gazebo"), "launch", "gazebo.launch.py"]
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
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gazebo_launch),
                launch_arguments={
                    "controllers": "true",
                    "run_immediately": LaunchConfiguration("run_immediately"),
                    "rviz": LaunchConfiguration("rviz"),
                    "headless": LaunchConfiguration("headless"),
                    "rviz_display": LaunchConfiguration("rviz_display"),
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
