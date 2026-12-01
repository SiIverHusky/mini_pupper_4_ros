# SPDX-License-Identifier: Apache-2.0
"""Your stack in one file. Each layer you started in its own terminal becomes one line below: add them in order, then
start everything with one command. stack.launch.py is one way to finish it.

    ros2 launch mini_pupper_4_bringup starter.launch.py gait:=rl
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as Lc, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def layer(name, **args):
    """One layer of the stack: name is the launch file's name without .launch.py, args are its arguments."""
    path = PathJoinSubstitution([FindPackageShare("mini_pupper_4_bringup"), "launch", name + ".launch.py"])
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items())


def generate_launch_description():
    gait, spawn = Lc("gait"), Lc("spawn")
    return LaunchDescription([
        DeclareLaunchArgument("gait", default_value="rl", description="rl or classic"),
        DeclareLaunchArgument("spawn", default_value="left_top", description="simulation: the start area"),
        layer("rviz"),
        layer("sim", spawn=spawn),
        # Add the other layers here, one line each, for example:
        #   layer("locomotion", gait=gait),
        # Which layers does the robot need, and in which order? Which ones need to know the gait?
    ])
