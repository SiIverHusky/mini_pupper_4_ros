# SPDX-License-Identifier: Apache-2.0
"""Layer 4: locomotion. Turns a velocity command on /cmd_vel into joint targets.

    ros2 launch mini_pupper_4_bringup locomotion.launch.py gait:=rl         # the RL walker, which also gets up
    ros2 launch mini_pupper_4_bringup locomotion.launch.py gait:=classic    # the Stanford trot

On a robot, policies:=FOLDER gives the walker this robot's own export (FOLDER/walker, FOLDER/getup, each with the robot's
calibration file); the default is the packaged policies.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import EqualsSubstitution, LaunchConfiguration as Lc
from launch_ros.actions import Node

from mini_pupper_4_bringup.mode import use_sim_time


def walker(context):
    params = {"use_sim_time": use_sim_time(), "rt_priority": int(Lc("rt_priority").perform(context)),
              "turn_creep": float(Lc("turn_creep").perform(context)), "turn_wz": float(Lc("turn_wz").perform(context)),
              "climb_vx": float(Lc("climb_vx").perform(context)), "burst_vx": float(Lc("burst_vx").perform(context)),
              "vx_max": float(Lc("vx_max").perform(context))}
    folder = os.path.expanduser(Lc("policies").perform(context))
    if folder:
        params.update(policy_dir=os.path.join(folder, "walker"), getup_policy_dir=os.path.join(folder, "getup"))
    return [Node(package="mini_pupper_4_rl_walker", executable="walker", output="screen", parameters=[params],
                 condition=IfCondition(EqualsSubstitution(Lc("gait"), "rl")))]


def generate_launch_description():
    t = use_sim_time()
    return LaunchDescription([
        DeclareLaunchArgument("gait", default_value="rl", description="rl (the RL walker) or classic (the Stanford trot)"),
        DeclareLaunchArgument("policies", default_value="",
                              description="this robot's policy folder (walker/, getup/); empty: the packaged policies"),
        DeclareLaunchArgument("rt_priority", default_value="0" if t else "40",
                              description="the RL walker's real-time priority on the robot (0: none)"),
        DeclareLaunchArgument("turn_wz", default_value="1.0",
                              description="the slowest turn on the spot (rad/s) sent to the RL walker (0: as commanded)"),
        DeclareLaunchArgument("burst_vx", default_value="0.0",
                              description="forward speed (m/s) the RL walker sends for 3 s when a stall is reported (0: off)"),
        DeclareLaunchArgument("vx_max", default_value="0.12", description="the RL walker's forward speed cap (m/s, up to 0.20)"),
        DeclareLaunchArgument("climb_vx", default_value="0.0",
                              description="forward speed (m/s) the RL walker keeps while tilted on an obstacle (0: off)"),
        DeclareLaunchArgument("turn_creep", default_value="0.0",
                              description="forward speed (m/s) added to a turn on the spot (0: none)"),
        OpaqueFunction(function=walker),
        Node(package="mini_pupper_4_control", executable="stanford_locomotion", output="screen",
             parameters=[{"use_sim_time": t}], condition=IfCondition(EqualsSubstitution(Lc("gait"), "classic"))),
    ])
