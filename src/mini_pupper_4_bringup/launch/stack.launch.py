# SPDX-License-Identifier: Apache-2.0
"""The whole stack in one file: every layer, in order. This is the answer to the starter file.

    ros2 launch mini_pupper_4_bringup stack.launch.py gait:=rl          # or gait:=classic

On the robot (MP4_MODE=robot) the legs stay idle until the stack is up and you call
    ros2 service call /mp4_driver/arm std_srvs/srv/Trigger
policies:=FOLDER is this robot's policy folder (its calibration), scale:=X its measured odometry scale.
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
    gait, spawn, policies = Lc("gait"), Lc("spawn"), Lc("policies")
    return LaunchDescription([
        DeclareLaunchArgument("gait", default_value="rl", description="rl or classic"),
        DeclareLaunchArgument("spawn", default_value="left_top", description="simulation: the start area"),
        DeclareLaunchArgument("policies", default_value="", description="robot: this robot's policy folder"),
        DeclareLaunchArgument("rviz", default_value="true" if mode() == "sim" else "false"),
        DeclareLaunchArgument("scale", default_value="", description="robot: its measured odometry scale"),
        DeclareLaunchArgument("nav_params", default_value="", description="a Nav2 parameters file instead of the gait's"),
        DeclareLaunchArgument("port", default_value="/dev/ttyAMA0", description="robot: the servo board's serial port"),
        DeclareLaunchArgument("lidar", default_value="true", description="robot: also start the lidar"),
        DeclareLaunchArgument("servo_mode", default_value="pwm", description="robot: pwm or current (the servos' control mode)"),
        DeclareLaunchArgument("stall", default_value="off", description="off, log or on: notice a walker walking in place"),
        DeclareLaunchArgument("estop_file", default_value="", description="robot: the driver goes limp when this file exists"),
        DeclareLaunchArgument("turn_wz", default_value="1.0",
                              description="the slowest turn on the spot (rad/s) the RL walker sends (0: as commanded)"),
        DeclareLaunchArgument("burst_vx", default_value="0.0",
                              description="forward speed (m/s) the RL walker sends for 3 s at a reported stall (0: off)"),
        DeclareLaunchArgument("vx_max", default_value="0.12",
                              description="the RL walker's and the odometry's forward speed cap (m/s, up to 0.20)"),
        DeclareLaunchArgument("climb_vx", default_value="0.0",
                              description="forward speed (m/s) the RL walker keeps while tilted on an obstacle (0: off)"),
        DeclareLaunchArgument("turn_creep", default_value="0.0",
                              description="forward speed (m/s) the RL walker adds to a turn on the spot (0: none)"),
        layer("sim", spawn=spawn) if mode() == "sim" else layer(
            "robot", policies=policies, arm_on_request="true", port=Lc("port"), lidar=Lc("lidar"),
            servo_mode=Lc("servo_mode"), estop_file=Lc("estop_file")),
        layer("description"),
        layer("perception"),
        layer("locomotion", gait=gait, policies=policies, turn_creep=Lc("turn_creep"), turn_wz=Lc("turn_wz"),
              climb_vx=Lc("climb_vx"), burst_vx=Lc("burst_vx"), vx_max=Lc("vx_max")),
        layer("odometry", gait=gait, spawn=spawn, scale=Lc("scale"), stall=Lc("stall"), vx_max=Lc("vx_max")),
        layer("slam"),
        layer("navigation", gait=gait, params_file=Lc("nav_params")),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("mini_pupper_4_bringup"), "launch", "rviz.launch.py"])), condition=IfCondition(Lc("rviz"))),
    ])
