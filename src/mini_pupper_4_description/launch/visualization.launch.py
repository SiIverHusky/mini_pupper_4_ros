#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (
    Command,
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("mini_pupper_4_description")
    model_path = PathJoinSubstitution(
        [package_share, "urdf", "sku_2_urdf_fixed.urdf"]
    )
    joint_state_config = PathJoinSubstitution(
        [package_share, "config", "standing_joint_states.yaml"]
    )
    rviz_config = PathJoinSubstitution(
        [package_share, "rviz", "mini_pupper_4.rviz"]
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    publish_joint_states = LaunchConfiguration("publish_joint_states")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use the ROS simulation clock.",
            ),
            DeclareLaunchArgument(
                "publish_joint_states",
                default_value="true",
                description="Publish the calibrated standing pose at 30 Hz.",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="false",
                description="Open the preconfigured RViz2 robot view.",
            ),
            DeclareLaunchArgument(
                "rviz_display",
                default_value=EnvironmentVariable("RVIZ_DISPLAY", default_value=":100"),
                description="X display for the separate RViz2 noVNC desktop.",
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                parameters=[
                    {
                        "robot_description": ParameterValue(
                            Command(["cat ", model_path]), value_type=str
                        ),
                        "publish_frequency": 30.0,
                        "use_sim_time": use_sim_time,
                    }
                ],
            ),
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
                arguments=[model_path],
                parameters=[joint_state_config, {"use_sim_time": use_sim_time}],
                condition=IfCondition(publish_joint_states),
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", rviz_config],
                parameters=[{"use_sim_time": use_sim_time}],
                additional_env={"DISPLAY": LaunchConfiguration("rviz_display")},
                condition=IfCondition(LaunchConfiguration("rviz")),
                output="screen",
            ),
        ]
    )
