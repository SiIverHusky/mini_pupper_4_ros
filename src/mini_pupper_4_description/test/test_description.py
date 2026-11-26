from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


PACKAGE_DIR = Path(__file__).resolve().parents[1]


def test_urdf_meshes_exist():
    urdf_path = PACKAGE_DIR / "urdf" / "sku_2_urdf_fixed.urdf"
    robot = ET.parse(urdf_path).getroot()
    meshes = robot.findall(".//mesh")

    assert len(robot.findall(".//visual/geometry/mesh")) == 36
    collision_meshes = robot.findall(".//collision/geometry/mesh")
    assert len(collision_meshes) == 13
    assert all("/parts/" not in mesh.attrib["filename"] for mesh in collision_meshes)

    filenames = [mesh.attrib["filename"] for mesh in meshes]
    prefix = "package://mini_pupper_4_description/meshes/"
    assert len(filenames) == 49
    assert all(filename.startswith(prefix) for filename in filenames)
    assert len(set(filenames)) == 49
    for filename in filenames:
        assert (PACKAGE_DIR / "meshes" / filename.removeprefix(prefix)).is_file()


def test_visual_materials_match_sku2_palette():
    robot = ET.parse(PACKAGE_DIR / "urdf" / "sku_2_urdf_fixed.urdf").getroot()
    expected_palette = {
        "yellow": "1 0.88 0.2 1",
        "dark": "0.13 0.13 0.14 1",
        "body": "0.07 0.07 0.08 1",
        "frame": "1 0.88 0.2 1",
        "motor": "0.07 0.07 0.08 1",
        "motor_bracket": "0.07 0.07 0.08 1",
        "motor_flange": "0.55 0.56 0.58 1",
        "thigh_plate": "0.13 0.13 0.14 1",
        "thigh_horn": "0.07 0.07 0.08 1",
        "thigh_other": "0.13 0.13 0.14 1",
        "shin": "0.13 0.13 0.14 1",
        "foot": "0.07 0.07 0.08 1",
    }
    materials = {
        material.attrib["name"]: material.find("color").attrib["rgba"]
        for material in robot.findall("material")
    }
    visual_materials = {
        visual.find("material").attrib["name"]
        for visual in robot.findall(".//visual")
    }

    assert materials == expected_palette
    assert visual_materials == set(expected_palette)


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
