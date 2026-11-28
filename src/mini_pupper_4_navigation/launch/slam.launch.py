#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("mini_pupper_4_navigation")
    start_lidar = LaunchConfiguration("start_lidar")
    use_sim_time = LaunchConfiguration("use_sim_time")
    rviz = LaunchConfiguration("rviz")

    return LaunchDescription([
        DeclareLaunchArgument(
            "start_lidar", default_value="true",
            description="Start the physical LD06; set false when Gazebo supplies /scan.",
        ),
        DeclareLaunchArgument("port", default_value="/dev/ttyAMA2"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "slam_params_file", default_value=PathJoinSubstitution([share, "config", "slam_toolbox.yaml"]),
            description="slam_toolbox parameters (default: this package's slam_toolbox.yaml).",
        ),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument(
            "rviz_display", default_value=EnvironmentVariable("RVIZ_DISPLAY", default_value=":100")
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([share, "launch", "lidar.launch.py"])
            ),
            condition=IfCondition(start_lidar),
            launch_arguments={
                "port": LaunchConfiguration("port"),
                "use_sim_time": use_sim_time,
            }.items(),
        ),
        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=[
                LaunchConfiguration("slam_params_file"),
                {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
            ],
        ),
        Node(
            package="mini_pupper_4_navigation",
            executable="map_bounds.py",
            name="bounded_map_publisher",
            output="screen",
            parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_slam",
            output="screen",
            parameters=[{
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "autostart": True,
                "bond_timeout": 10.0,
                "node_names": ["slam_toolbox"],
            }],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", PathJoinSubstitution([share, "rviz", "maze.rviz"])],
            parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
            additional_env={"DISPLAY": LaunchConfiguration("rviz_display")},
            condition=IfCondition(rviz),
            output="screen",
        ),
    ])
