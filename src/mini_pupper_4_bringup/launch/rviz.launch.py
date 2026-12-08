# SPDX-License-Identifier: Apache-2.0
"""RViz: the robot, the scan, the map, the plan. Start it first and watch each layer appear. Send a goal with the
"2D Goal Pose" button (map frame): it publishes /goal_pose, which Nav2's bt_navigator subscribes to. With MP4_MODE=robot
it shows the real robot (robot_link connects it)."""
import os

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from mini_pupper_4_bringup.mode import mode, use_sim_time


def generate_launch_description():
    view = "robot.rviz" if mode() == "robot" else "stack.rviz"
    config = PathJoinSubstitution([FindPackageShare("mini_pupper_4_bringup"), "config", view])
    display = os.environ.get("RVIZ_DISPLAY") or os.environ.get("DISPLAY", ":0")
    return LaunchDescription([
        Node(package="rviz2", executable="rviz2", output="screen", arguments=["-d", config],
             parameters=[{"use_sim_time": use_sim_time()}], additional_env={"DISPLAY": display}),
    ])
