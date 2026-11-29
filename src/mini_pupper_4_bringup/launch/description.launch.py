# SPDX-License-Identifier: Apache-2.0
"""Layer 2: the robot's description. robot_state_publisher turns the joint angles into the frames of every body part, so
the other layers know where the lidar and the IMU sit on the body."""
from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from mini_pupper_4_bringup.mode import use_sim_time


def generate_launch_description():
    xacro = PathJoinSubstitution([FindPackageShare("mini_pupper_4_mujoco"), "urdf", "mini_pupper_4.urdf.xacro"])
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": ParameterValue(Command(["xacro ", xacro]), value_type=str),
                          "use_sim_time": use_sim_time()}]),
    ])
