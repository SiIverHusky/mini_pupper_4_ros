# SPDX-License-Identifier: Apache-2.0
"""Layer 1, simulation: Mini Pupper 4 in the maze in MuJoCo. It publishes what the robot's own hardware does (joint
angles, the IMU, the raw lidar scan) and the simulator's clock, and takes joint targets from the locomotion layer. The
IMU's orientation is the robot's own estimate, and its gyro is noisy as a real one is.

    ros2 launch mini_pupper_4_bringup sim.launch.py            # start: left_top (also left_bottom_north)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as Lc
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("spawn", default_value="left_top", description="start area: left_top or left_bottom_north"),
        DeclareLaunchArgument("layout", default_value="maze",
                              description="maze, or a flat layout of walls: maze_walls, u_maze, grid35, grid30"),
        DeclareLaunchArgument("real_time_factor", default_value="1.0", description="below 1 on a slow laptop"),
        Node(package="mini_pupper_4_mujoco", executable="bridge", output="screen",
             parameters=[{"spawn": Lc("spawn"), "layout": ParameterValue(Lc("layout"), value_type=str),
                          "lidar_range_min": 0.02, "imu_attitude": "filter", "gyro_noise": 0.003,
                          "real_time_factor": ParameterValue(Lc("real_time_factor"), value_type=float)}]),
    ])
