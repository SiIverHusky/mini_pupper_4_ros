# SPDX-License-Identifier: Apache-2.0
"""Layer 7: navigation. Nav2 plans a path on the map and drives along it, sending /cmd_vel to the locomotion layer.
Each gait has its own parameters file, from mini_pupper_4_mujoco (the same files as its maze.launch.py): the RL walker
can neither turn in place nor walk slower than 0.08 m/s on the maze's steepest slope; the classic gait follows routes.

    ros2 launch mini_pupper_4_bringup navigation.launch.py gait:=rl
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as Lc, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml

from mini_pupper_4_bringup.mode import use_sim_time


def generate_launch_description():
    sim_time = str(use_sim_time()).lower()
    nav2_file = PythonExpression(["'nav2_stanford.yaml' if '", Lc("gait"), "' == 'classic' else 'nav2_rl_walker.yaml'"])
    # Every node in the file gets the same clock: Nav2's own launch file leaves some, such as the collision monitor, on
    # the file's value.
    params = RewrittenYaml(source_file=PathJoinSubstitution([FindPackageShare("mini_pupper_4_mujoco"), "config", nav2_file]),
                           root_key="", param_rewrites={"use_sim_time": sim_time}, convert_types=True)
    return LaunchDescription([
        DeclareLaunchArgument("gait", default_value="rl", description="rl or classic"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare("nav2_bringup"), "launch", "navigation_launch.py"])),
            launch_arguments={"params_file": params, "use_sim_time": sim_time,
                              "use_composition": "False", "autostart": "True"}.items()),
    ])
