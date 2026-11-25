from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


PACKAGE_DIR = Path(__file__).resolve().parents[1]


def test_urdf_meshes_exist():
    urdf_path = PACKAGE_DIR / "urdf" / "sku_2_urdf_fixed.urdf"
    robot = ET.parse(urdf_path).getroot()
    meshes = robot.findall(".//mesh")

    assert len(meshes) == 26
    filenames = [mesh.attrib["filename"] for mesh in meshes]
    prefix = "package://mini_pupper_4_description/meshes/"
    assert all(filename.startswith(prefix) for filename in filenames)
    assert len(set(filenames)) == 13
    for filename in filenames:
        assert (PACKAGE_DIR / "meshes" / filename.removeprefix(prefix)).is_file()


def test_standing_pose_covers_every_joint():
    robot = ET.parse(
        PACKAGE_DIR / "urdf" / "sku_2_urdf_fixed.urdf"
    ).getroot()
    joints = {joint.attrib["name"] for joint in robot.findall("joint")}
    config = yaml.safe_load(
        (PACKAGE_DIR / "config" / "standing_joint_states.yaml").read_text()
    )
    parameters = config["/**"]["ros__parameters"]
    zeros = parameters["zeros"]

    assert set(zeros) == joints
    assert len(joints) == 12
    assert parameters["rate"] == 30
    assert parameters["publish_default_positions"] is True
    assert zeros["front_right_leg_upper_joint"] == 0.18360514665129954
    assert zeros["front_left_leg_upper_joint"] == -0.18360514665129954
    assert zeros["back_right_leg_lower_joint"] == 0.24023235423225536
    assert zeros["back_left_leg_lower_joint"] == -0.24023235423225536
