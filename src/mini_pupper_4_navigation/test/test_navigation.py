import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import pytest
import yaml
from nav_msgs.msg import OccupancyGrid


PACKAGE = "mini_pupper_4_navigation"


def test_launch_files_compile():
    share = Path(get_package_share_directory(PACKAGE))
    for launch in (share / "launch").glob("*.launch.py"):
        compile(launch.read_text(), str(launch), "exec")


@pytest.mark.parametrize("launch_name", ["lidar.launch.py", "slam.launch.py", "navigation.launch.py", "maze.launch.py"])
def test_launch_descriptions_load(launch_name):
    launch = Path(get_package_share_directory(PACKAGE)) / "launch" / launch_name
    spec = importlib.util.spec_from_file_location(launch.stem, launch)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert module.generate_launch_description() is not None


def test_slam_configuration():
    share = Path(get_package_share_directory(PACKAGE))
    with (share / "config" / "slam_toolbox.yaml").open() as stream:
        config = yaml.safe_load(stream)["slam_toolbox"]["ros__parameters"]
    assert config["odom_frame"] == "odom"
    assert config["base_frame"] == "base_link"
    assert config["scan_topic"] == "/scan"
    assert config["use_lifecycle_manager"] is True
    assert config["min_laser_range"] == pytest.approx(0.12)
    assert config["max_laser_range"] == pytest.approx(8.0)


def test_nav2_collision_monitor_drives_stanford():
    share = Path(get_package_share_directory(PACKAGE))
    with (share / "config" / "nav2.yaml").open() as stream:
        config = yaml.safe_load(stream)
    collision = config["collision_monitor"]["ros__parameters"]
    assert collision["cmd_vel_in_topic"] == "cmd_vel_smoothed"
    assert collision["cmd_vel_out_topic"] == "cmd_vel"
    global_costmap = config["global_costmap"]["global_costmap"]["ros__parameters"]
    assert global_costmap["width"] == 6
    assert global_costmap["height"] == 6
    assert "static_layer" in global_costmap["plugins"]
    assert global_costmap["static_layer"]["map_topic"] == "/map_for_navigation"
    controller = config["controller_server"]["ros__parameters"]["FollowPath"]
    assert controller["plugin"] == "dwb_core::DWBLocalPlanner"
    assert controller["max_vel_y"] > 0


def test_bounded_map_preserves_metric_cells():
    script = Path(__file__).parents[1] / "mini_pupper_4_navigation" / "map_bounds.py"
    spec = importlib.util.spec_from_file_location("map_bounds", script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    source = OccupancyGrid()
    source.header.frame_id = "map"
    source.info.resolution = 0.05
    source.info.width = 2
    source.info.height = 2
    source.info.origin.position.x = -0.05
    source.info.origin.position.y = -0.05
    source.data = [0, 50, 75, 100]

    result = module.fit_map_to_bounds(source)

    assert result.info.width == 120
    assert result.info.height == 120
    assert result.info.origin.position.x == -3.0
    assert list(result.data[59 * 120 + 59:59 * 120 + 61]) == [0, 50]
    assert list(result.data[60 * 120 + 59:60 * 120 + 61]) == [75, 100]
    assert result.data[0] == -1
