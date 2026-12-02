# SPDX-License-Identifier: Apache-2.0
"""Layer 6: mapping. slam_toolbox builds the map from the scans and keeps the robot's place on it (map -> odom),
correcting the odometry's drift. In simulation the RL walker uses the settings for narrow passages
(mini_pupper_4_mujoco/config/slam_maze.yaml: walls from 0.02 m, 2.5 cm cells) and the classic gait keeps
mini_pupper_4_navigation's defaults, as maze.launch.py does. The robot uses config/slam_robot.yaml: the same settings
with a wider scan-matching window.

    ros2 launch mini_pupper_4_bringup slam.launch.py gait:=rl
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as Lc, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from mini_pupper_4_bringup.mode import use_sim_time


def layer(context):
    args = {"start_lidar": "false", "use_sim_time": str(use_sim_time()).lower()}
    if not use_sim_time():
        args["slam_params_file"] = PathJoinSubstitution([FindPackageShare("mini_pupper_4_bringup"), "config", "slam_robot.yaml"])
    elif Lc("gait").perform(context) != "classic":
        args["slam_params_file"] = PathJoinSubstitution([FindPackageShare("mini_pupper_4_mujoco"), "config", "slam_maze.yaml"])
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("mini_pupper_4_navigation"), "launch", "slam.launch.py"])),
        launch_arguments=args.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gait", default_value="rl", description="rl or classic"),
        OpaqueFunction(function=layer),
    ])
