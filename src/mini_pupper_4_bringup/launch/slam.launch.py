# SPDX-License-Identifier: Apache-2.0
"""Layer 6: mapping. slam_toolbox builds the map from the scans and keeps the robot's place on it (map -> odom),
correcting the odometry's drift. Simulation and robot use the same settings, config/slam_robot.yaml: walls seen from
0.02 m, 2.5 cm cells, a 0.5 m scan-matching window.

    ros2 launch mini_pupper_4_bringup slam.launch.py
"""
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from mini_pupper_4_bringup.mode import use_sim_time


def generate_launch_description():
    # rviz false: RViz is rviz.launch.py's; without it stack.launch.py's rviz argument reaches the included file too.
    # In a group, so that these arguments don't reach the launch files that follow in stack.launch.py.
    args = {"start_lidar": "false", "use_sim_time": str(use_sim_time()).lower(), "rviz": "false",
            "slam_params_file": PathJoinSubstitution([FindPackageShare("mini_pupper_4_bringup"), "config", "slam_robot.yaml"])}
    return LaunchDescription([
        GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare("mini_pupper_4_navigation"), "launch", "slam.launch.py"])),
            launch_arguments=args.items())]),
    ])
