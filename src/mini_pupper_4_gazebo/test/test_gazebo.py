import os
from pathlib import Path
import subprocess
import struct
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
    course = root.find(".//model[@name='obstacle_course_c']")
    assert course is not None
    assert course.findtext("pose") == "-0.725 0.35 0 0 0 0"
    meshes = course.findall(".//mesh")
    assert len(meshes) == 2
    for mesh in meshes:
        assert mesh.findtext("uri") == "../meshes/obstacle_course_c.stl"
        assert mesh.findtext("scale") == "0.001 0.001 0.001"
    assert (share / "meshes" / "obstacle_course_c.stl").is_file()
    assert root.find(".//model[@name='maze_exit']/pose").text == "0.55 0 0.085 0 0 0"
    result = subprocess.run(["gz", "sdf", "-p", str(world)], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    result = subprocess.run(
        ["gz", "sim", "-s", "-r", "--iterations", "1", str(world)],
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr


def test_obstacle_course_mesh_dimensions():
    share = Path(get_package_share_directory(PACKAGE))
    data = (share / "meshes" / "obstacle_course_c.stl").read_bytes()
    triangle_count = struct.unpack_from("<I", data, 80)[0]
    assert triangle_count == 1464
    assert len(data) == 84 + 50 * triangle_count

    vertices = []
    for index in range(triangle_count):
        values = struct.unpack_from("<12fH", data, 84 + 50 * index)
        vertices.extend(values[offset:offset + 3] for offset in (3, 6, 9))
    minimum = tuple(min(vertex[axis] for vertex in vertices) for axis in range(3))
    maximum = tuple(max(vertex[axis] for vertex in vertices) for axis in range(3))
    assert minimum == pytest.approx((-25.0, -725.0, 0.0))
    assert maximum == pytest.approx((1475.0, 25.0, 270.0))
