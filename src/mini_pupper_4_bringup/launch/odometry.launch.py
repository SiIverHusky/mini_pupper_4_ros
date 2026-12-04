# SPDX-License-Identifier: Apache-2.0
"""Layer 5: odometry and sensor fusion. The leg odometry turns the walking command into a speed (times a scale measured
for each gait), and an EKF fuses it with the gyro's turn rate into /odom and the odom -> base_link frame.

    ros2 launch mini_pupper_4_bringup odometry.launch.py gait:=rl      # gait: the same as the locomotion layer's
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration as Lc, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from mini_pupper_4_bringup.mode import GAITS, mode, use_sim_time

SCALE = {"rl": 0.95, "classic": 0.93}     # achieved / commanded speed, measured over 1 m straight on a flat floor in simulation


def layer(context):
    gait = context.perform_substitution(Lc("gait"))
    scale = context.perform_substitution(Lc("scale")) or str(SCALE[gait])
    params = {"use_sim_time": use_sim_time()}
    if mode() == "sim":                    # start at the simulator's spawn point, so the map lines up with the course
        from mini_pupper_4_mujoco.course import get_start
        x, y, yaw = get_start(context.perform_substitution(Lc("layout")), context.perform_substitution(Lc("spawn")))
        params["initial_state"] = [x, y, 0.0, 0.0, 0.0, yaw] + [0.0] * 9
    return [
        Node(package="mini_pupper_4_bringup", executable="odometry", output="screen",
             parameters=[{"use_sim_time": use_sim_time(), "gait": GAITS[gait],
                          "scale_x": float(scale), "scale_y": float(scale),
                          "stall": context.perform_substitution(Lc("stall")),
                          "vx_max": float(context.perform_substitution(Lc("vx_max")))}]),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node", output="screen",
             parameters=[PathJoinSubstitution([FindPackageShare("mini_pupper_4_bringup"), "config", "ekf.yaml"]), params],
             remappings=[("odometry/filtered", "odom")]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gait", default_value="rl", description="rl or classic"),
        DeclareLaunchArgument("scale", default_value="", description="this robot's measured scale (empty: the default)"),
        DeclareLaunchArgument("stall", default_value="off",
                              description="off, log or on: notice a walker walking in place (on: Nav2 then backs up and retries)"),
        DeclareLaunchArgument("vx_max", default_value="0.12", description="the forward speed cap the walker uses (m/s)"),
        DeclareLaunchArgument("spawn", default_value="left_top", description="simulation: the start area"),
        DeclareLaunchArgument("layout", default_value="maze", description="simulation: the layout the start is in"),
        OpaqueFunction(function=layer),
    ])
