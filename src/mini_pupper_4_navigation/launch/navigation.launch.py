#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    share = FindPackageShare("mini_pupper_4_navigation")
    use_sim_time = LaunchConfiguration("use_sim_time")
    configured_params = RewrittenYaml(
        source_file=PathJoinSubstitution([share, "config", "nav2.yaml"]),
        root_key="",
        param_rewrites={"use_sim_time": use_sim_time},
        convert_types=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("start_lidar", default_value="true"),
        DeclareLaunchArgument("port", default_value="/dev/ttyAMA2"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("rviz_display", default_value=":100"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([share, "launch", "slam.launch.py"])),
            launch_arguments={
                "start_lidar": LaunchConfiguration("start_lidar"),
                "port": LaunchConfiguration("port"),
                "use_sim_time": use_sim_time,
                "rviz": LaunchConfiguration("rviz"),
                "rviz_display": LaunchConfiguration("rviz_display"),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("nav2_bringup"), "launch", "navigation_launch.py"
            ])),
            launch_arguments={
                "use_sim_time": use_sim_time,
                "params_file": configured_params,
                "use_composition": "False",
                "autostart": "true",
            }.items(),
        ),
    ])
