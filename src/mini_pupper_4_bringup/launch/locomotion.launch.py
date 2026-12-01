# SPDX-License-Identifier: Apache-2.0
"""Layer 4: locomotion. Turns a velocity command on /cmd_vel into joint targets.

    ros2 launch mini_pupper_4_bringup locomotion.launch.py gait:=rl         # the RL walker, which also gets up
    ros2 launch mini_pupper_4_bringup locomotion.launch.py gait:=classic    # the Stanford trot
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EqualsSubstitution, LaunchConfiguration as Lc
from launch_ros.actions import Node

from mini_pupper_4_bringup.mode import use_sim_time


def generate_launch_description():
    t = use_sim_time()
    return LaunchDescription([
        DeclareLaunchArgument("gait", default_value="rl", description="rl (the RL walker) or classic (the Stanford trot)"),
        Node(package="mini_pupper_4_rl_walker", executable="walker", output="screen",
             parameters=[{"use_sim_time": t}], condition=IfCondition(EqualsSubstitution(Lc("gait"), "rl"))),
        Node(package="mini_pupper_4_control", executable="stanford_locomotion", output="screen",
             parameters=[{"use_sim_time": t}], condition=IfCondition(EqualsSubstitution(Lc("gait"), "classic"))),
    ])
