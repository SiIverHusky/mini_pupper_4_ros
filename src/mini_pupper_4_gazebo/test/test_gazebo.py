from pathlib import Path
import xml.etree.ElementTree as ET

import xacro


PACKAGE_DIR = Path(__file__).resolve().parents[1]


def test_gazebo_wrapper_preserves_model_and_adds_joint_states():
    source = PACKAGE_DIR / "urdf" / "mini_pupper_4_gazebo.urdf.xacro"
    document = xacro.process_file(str(source))
    robot = ET.fromstring(document.toxml())

    assert len(robot.findall("link")) == 13
    assert len(robot.findall("joint")) == 12
    plugins = robot.findall("./gazebo/plugin")
    assert len(plugins) == 1
    assert plugins[0].attrib["filename"] == "gz-sim-joint-state-publisher-system"
    assert plugins[0].findtext("topic") == "joint_states"


def test_workshop_world_has_physics_and_ground():
    world_path = PACKAGE_DIR / "worlds" / "mini_pupper_4.sdf"
    world = ET.parse(world_path).getroot().find("world")

    assert world is not None
    assert world.attrib["name"] == "mini_pupper_4"
    assert world.find("plugin[@name='gz::sim::systems::Physics']") is not None
    assert world.find("plugin[@name='gz::sim::systems::UserCommands']") is not None
    assert world.find("plugin[@name='gz::sim::systems::SceneBroadcaster']") is not None
    assert world.find("model[@name='ground_plane']") is not None
