import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
import yaml


PACKAGE = "mini_pupper_4_gazebo"


def process_xacro(*arguments):
    model = Path(get_package_share_directory(PACKAGE)) / "urdf" / "mini_pupper_4_gazebo.urdf.xacro"
    result = subprocess.run(
        ["xacro", str(model), *arguments], check=True, capture_output=True, text=True
    )
    return ET.fromstring(result.stdout)


@pytest.mark.parametrize(
    "arguments, expected_count",
    [(["use_ros2_control:=false"], 0), (["use_ros2_control:=true"], 1)],
)
def test_controller_configuration_is_conditional(arguments, expected_count):
    root = process_xacro(*arguments)
    plugins = root.findall("gazebo/plugin[@filename='libgz_ros2_control-system.so']")
    assert len(plugins) == expected_count
    if expected_count:
        assert plugins[0].attrib["name"] == "gz_ros2_control::GazeboSimROS2ControlPlugin"


def test_lidar_and_odometry_are_optional():
    plain = process_xacro()
    assert not plain.findall(".//sensor[@type='gpu_lidar']")
    assert not plain.findall(".//plugin[@name='gz::sim::systems::OdometryPublisher']")

    equipped = process_xacro("lidar:=true", "odometry:=true")
    sensor = equipped.find(".//sensor[@type='gpu_lidar']")
    assert sensor is not None
    assert sensor.findtext("topic") == "/scan"
    assert sensor.findtext("lidar/range/min") == "0.12"
    assert sensor.findtext("lidar/range/max") == "8.0"
    lidar = equipped.find(".//link[@name='lidar_link']")
    assert lidar is not None
    assert equipped.find(".//joint[@name='lidar_joint']/origin").attrib["xyz"] == "-0.0612 0.0005 0.0685"
    odometry = equipped.find(".//plugin[@name='gz::sim::systems::OdometryPublisher']")
    assert odometry is not None
    assert odometry.findtext("odom_topic") == "/odom"
    assert odometry.findtext("robot_base_frame") == "base_link"
    assert odometry.findtext("odom_frame") == "odom"


def test_controller_parameter_file():
    share = Path(get_package_share_directory(PACKAGE))
    with (share / "config" / "controllers.yaml").open() as stream:
        config = yaml.safe_load(stream)
    joints = config["joint_trajectory_controller"]["ros__parameters"]["joints"]
    assert len(joints) == 12
    assert len(set(joints)) == 12
    controller_manager = config["controller_manager"]["ros__parameters"]
    assert controller_manager["update_rate"] == 200


def test_maze_world_is_valid_sdf():
    share = Path(get_package_share_directory(PACKAGE))
    world = share / "worlds" / "maze.sdf"
    root = ET.parse(world).getroot()
    assert root.find("world").attrib["name"] == "mini_pupper_4_maze"
    assert root.find(".//model[@name='maze_exit']") is not None
    result = subprocess.run(["gz", "sdf", "-p", str(world)], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
