# SPDX-License-Identifier: Apache-2.0
"""Layer 3: perception. The lidar scans a flat plane; when the body tilts on a slope that plane hits the floor and the
map would fill with walls that aren't there. The scan leveller uses the IMU to drop those floor hits: scan_raw -> scan."""
from launch import LaunchDescription
from launch_ros.actions import Node

from mini_pupper_4_bringup.mode import use_sim_time


def generate_launch_description():
    return LaunchDescription([
        Node(package="mini_pupper_4_mujoco", executable="scan_tilt_filter", output="screen",
             # the robot's LD06 sends 500-504 beams a turn; SLAM Toolbox drops scans whose count differs from its first
             parameters=[{"use_sim_time": use_sim_time(), "beams": 0 if use_sim_time() else 500}]),
    ])
