# SPDX-License-Identifier: Apache-2.0
"""The whole stack in one file: every layer, in order. This is the answer to the starter file.

    ros2 launch mini_pupper_4_bringup stack.launch.py gait:=rl          # or gait:=classic
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as Lc, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from mini_pupper_4_bringup.mode import mode


def layer(name, **args):
    path = PathJoinSubstitution([FindPackageShare("mini_pupper_4_bringup"), "launch", name + ".launch.py"])
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items())


def generate_launch_description():
    gait, spawn = Lc("gait"), Lc("spawn")
    return LaunchDescription([
        DeclareLaunchArgument("gait", default_value="rl", description="rl or classic"),
        DeclareLaunchArgument("spawn", default_value="left_top", description="simulation: the start area"),
        DeclareLaunchArgument("rviz", default_value="true" if mode() == "sim" else "false"),
        layer("sim", spawn=spawn) if mode() == "sim" else layer("robot"),
        layer("description"),
        layer("perception"),
        layer("locomotion", gait=gait),
        layer("odometry", gait=gait, spawn=spawn),
        layer("slam"),
        layer("navigation", gait=gait),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("mini_pupper_4_bringup"), "launch", "rviz.launch.py"])), condition=IfCondition(Lc("rviz"))),
    ])
