# SPDX-License-Identifier: Apache-2.0
"""Layer 6: mapping. slam_toolbox builds the map from the scans and keeps the robot's place on it (map -> odom),
correcting the odometry's drift."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from mini_pupper_4_bringup.mode import use_sim_time


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare("mini_pupper_4_navigation"), "launch", "slam.launch.py"])),
            launch_arguments={"start_lidar": "false", "use_sim_time": str(use_sim_time()).lower()}.items()),
    ])
