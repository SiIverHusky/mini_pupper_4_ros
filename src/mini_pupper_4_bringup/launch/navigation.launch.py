# SPDX-License-Identifier: Apache-2.0
"""Layer 7: navigation. Nav2 plans a path on the map and drives along it, sending /cmd_vel to the locomotion layer.
In simulation each gait has its own parameters file from mini_pupper_4_mujoco (the same files as its maze.launch.py):
nav2_rl_walker.yaml for the RL walker, with the robot's settings, and nav2_stanford.yaml for the classic gait, which
follows routes. On the robot (MP4_MODE=robot) the gait's nav2_<gait>_robot.yaml from this package is used;
params_file:= gives Nav2 a file of your own instead. A file whose behaviour server reads `behavior_footprint` (the
back-up's own, inset footprint) also gets the node that publishes it.

    ros2 launch mini_pupper_4_bringup navigation.launch.py gait:=rl
    ros2 launch mini_pupper_4_bringup navigation.launch.py gait:=rl params_file:=/path/to/my_nav2.yaml
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as Lc, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml

from mini_pupper_4_bringup import behavior_footprint
from mini_pupper_4_bringup.mode import use_sim_time


def layer(context):
    sim_time = str(use_sim_time()).lower()
    source = os.path.expanduser(Lc("params_file").perform(context))
    if not source:
        if use_sim_time():
            name = "nav2_stanford.yaml" if Lc("gait").perform(context) == "classic" else "nav2_rl_walker.yaml"
            source = PathJoinSubstitution([FindPackageShare("mini_pupper_4_mujoco"), "config", name]).perform(context)
        else:
            name = "nav2_" + Lc("gait").perform(context) + "_robot.yaml"
            source = PathJoinSubstitution([FindPackageShare("mini_pupper_4_bringup"), "config", name]).perform(context)
    # Every node in the file gets the same clock: Nav2's own launch file leaves some, such as the collision monitor, on
    # the file's value.
    params = RewrittenYaml(source_file=source, root_key="", param_rewrites={"use_sim_time": sim_time}, convert_types=True)
    actions = []
    if behavior_footprint.used_by(source):
        actions.append(Node(package="mini_pupper_4_bringup", executable="behavior_footprint", output="screen",
                            parameters=[{"use_sim_time": use_sim_time()}]))
    return actions + [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("nav2_bringup"), "launch", "navigation_launch.py"])),
        launch_arguments={"params_file": params, "use_sim_time": sim_time,
                          "use_composition": "False", "autostart": "True"}.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gait", default_value="rl", description="rl or classic"),
        DeclareLaunchArgument("params_file", default_value="", description="a Nav2 parameters file instead of the gait's"),
        OpaqueFunction(function=layer),
    ])
