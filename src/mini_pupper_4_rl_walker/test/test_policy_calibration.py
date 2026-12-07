# SPDX-License-Identifier: Apache-2.0
"""The walker takes the robot's calibration from its policy folders and refuses folders that don't match (no ROS)."""
import json
import shutil
from pathlib import Path

import pytest
from mini_pupper_4_rl_walker.getup import Locomotion
from mini_pupper_4_rl_walker.walker import Walker


def packaged():
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory("mini_pupper_4_policies")) / "policies"
    except Exception:                                    # no ROS environment: the source tree's copy
        return Path(__file__).resolve().parents[2] / "mini_pupper_4_policies" / "policies"


def copy(src, dst):
    shutil.copytree(src, dst)
    return dst


def test_packaged_pair_loads():
    loco = Locomotion(str(packaged() / "walker"), str(packaged() / "getup"), log=lambda s: None)
    assert loco.walker.contract_path.name.endswith("_contract.json")


def test_folder_without_calibration_is_refused(tmp_path):
    folder = copy(packaged() / "walker", tmp_path / "walker")
    for f in folder.glob("*_contract.json"):
        f.unlink()
    with pytest.raises(ValueError, match="no calibration file"):
        Walker(str(folder))


def test_pair_with_different_calibration_files_is_refused(tmp_path):
    walker = copy(packaged() / "walker", tmp_path / "walker")
    getup = copy(packaged() / "getup", tmp_path / "getup")
    (path,) = getup.glob("*_contract.json")
    data = json.loads(path.read_text())
    from mp4_rl import paths
    data.setdefault("earlier_calibrations", []).append({"sha256": paths.sha256(path)})
    path.write_text(json.dumps(data, indent=1))           # the same calibration, written as another file
    with pytest.raises(ValueError, match="different calibrations"):
        Locomotion(str(walker), str(getup), log=lambda s: None)
