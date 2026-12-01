# SPDX-License-Identifier: Apache-2.0
"""Layer 1, the real robot (run on its Raspberry Pi, MP4_MODE=robot): the driver for the servo board (joint angles, the IMU;
joint targets from the locomotion layer) and the lidar, which publishes scan_raw like the simulator.

    ros2 launch mini_pupper_4_bringup robot.launch.py                       # publish only: nothing moves
    ros2 launch mini_pupper_4_bringup robot.launch.py publish_only:=false   # the legs follow the locomotion layer
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as Lc
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("publish_only", default_value="true", description="true: sensors only, the servos stay idle"),
        DeclareLaunchArgument("port", default_value="/dev/ttyAMA0", description="the servo board's serial port"),
        DeclareLaunchArgument("getup", default_value="off",
                              description="off: a fall turns the servos off; auto: the get-up, if the firmware has its mode"),
        DeclareLaunchArgument("lidar_port", default_value="/dev/ttyAMA2", description="the lidar's serial port"),
        Node(package="mini_pupper_4_driver", executable="driver", output="screen",
             parameters=[{"port": Lc("port"), "getup": Lc("getup"),
                          "publish_only": ParameterValue(Lc("publish_only"), value_type=bool)}]),
        Node(package="ldlidar_stl_ros2", executable="ldlidar_stl_ros2_node", name="ld06", output="screen",
             respawn=True, respawn_delay=2.0,
             parameters=[{"product_name": "LDLiDAR_LD06", "topic_name": "scan_raw", "frame_id": "lidar_link",
                          "port_name": ParameterValue(Lc("lidar_port"), value_type=str), "port_baudrate": 230400,
                          "laser_scan_dir": True, "enable_angle_crop_func": False}]),
    ])
