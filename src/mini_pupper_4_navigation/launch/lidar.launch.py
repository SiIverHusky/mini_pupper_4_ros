#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    port = LaunchConfiguration("port")
    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription([
        DeclareLaunchArgument(
            "port", default_value="/dev/ttyAMA2",
            description="LD06 serial device; use /dev/ttyUSB0 for a USB adapter.",
        ),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(
            package="ldlidar_stl_ros2",
            executable="ldlidar_stl_ros2_node",
            name="ld06",
            output="screen",
            respawn=True,
            respawn_delay=2.0,
            parameters=[{
                "product_name": "LDLiDAR_LD06",
                "topic_name": "scan",
                "frame_id": "lidar_link",
                "port_name": ParameterValue(port, value_type=str),
                "port_baudrate": 230400,
                "laser_scan_dir": True,
                "enable_angle_crop_func": False,
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            }],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_link_to_lidar_link",
            arguments=[
                "--x", "-0.0612", "--y", "0.0005", "--z", "0.0685",
                "--roll", "0", "--pitch", "0", "--yaw", "-1.5708",
                "--frame-id", "base_link", "--child-frame-id", "lidar_link",
            ],
            parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
            output="screen",
        ),
    ])
