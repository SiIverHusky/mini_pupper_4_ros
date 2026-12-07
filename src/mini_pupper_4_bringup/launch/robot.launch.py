# SPDX-License-Identifier: Apache-2.0
"""Layer 1, the real robot (run on its Raspberry Pi, MP4_MODE=robot): the driver for the servo board (joint angles, the IMU;
joint targets from the locomotion layer) and the lidar, which publishes scan_raw like the simulator.

    ros2 launch mini_pupper_4_bringup robot.launch.py                       # publish only: nothing moves
    ros2 launch mini_pupper_4_bringup robot.launch.py publish_only:=false   # the legs follow the locomotion layer
    ros2 launch mini_pupper_4_bringup robot.launch.py arm_on_request:=true  # nothing moves until
    ros2 service call /mp4_driver/arm std_srvs/srv/Trigger                  #   this is called

policies:=FOLDER (the same folder the locomotion layer gets) makes the driver check the robot against that folder's
calibration; the default is the packaged policies' calibration.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as Lc
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def driver(context):
    folder = os.path.expanduser(Lc("policies").perform(context))
    params = {"port": Lc("port"), "getup": ParameterValue(Lc("getup"), value_type=str),
              "publish_only": ParameterValue(Lc("publish_only"), value_type=bool),
              "arm_on_request": ParameterValue(Lc("arm_on_request"), value_type=bool),
              "rt_priority": ParameterValue(Lc("rt_priority"), value_type=int),
              "servo_mode": ParameterValue(Lc("servo_mode"), value_type=str),
              "estop_file": ParameterValue(Lc("estop_file"), value_type=str)}
    if folder:
        params["walker_policy_dir"] = os.path.join(folder, "walker")
    return [Node(package="mini_pupper_4_driver", executable="driver", output="screen", parameters=[params])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("publish_only", default_value="true", description="true: sensors only, the servos stay idle"),
        DeclareLaunchArgument("arm_on_request", default_value="false",
                              description="true: sensors only until the service /mp4_driver/arm is called"),
        DeclareLaunchArgument("rt_priority", default_value="50",
                              description="the driver's real-time priority (0: none)"),
        DeclareLaunchArgument("servo_mode", default_value="pwm",
                              description="pwm: the gains the policies were identified with; current: the servos' current loop"),
        DeclareLaunchArgument("estop_file", default_value="",
                              description="a path: the driver goes limp as soon as that file exists (empty: off)"),
        DeclareLaunchArgument("lidar", default_value="true", description="also start the lidar"),
        DeclareLaunchArgument("port", default_value="/dev/ttyAMA0", description="the servo board's serial port"),
        DeclareLaunchArgument("getup", default_value="off",
                              description="off: a fall turns the servos off; auto: the get-up, if the firmware has its mode"),
        DeclareLaunchArgument("lidar_port", default_value="/dev/ttyAMA2", description="the lidar's serial port"),
        DeclareLaunchArgument("policies", default_value="",
                              description="this robot's policy folder, for its calibration; empty: the packaged one"),
        OpaqueFunction(function=driver),
        Node(package="ldlidar_stl_ros2", executable="ldlidar_stl_ros2_node", name="ld06", output="screen",
             respawn=True, respawn_delay=2.0, condition=IfCondition(Lc("lidar")),
             parameters=[{"product_name": "LDLiDAR_LD06", "topic_name": "scan_raw", "frame_id": "lidar_link",
                          "port_name": ParameterValue(Lc("lidar_port"), value_type=str), "port_baudrate": 230400,
                          "laser_scan_dir": True, "enable_angle_crop_func": False}]),
    ])
