# SPDX-License-Identifier: Apache-2.0
"""Fixtures: the fake servo board of mini_pupper_4_rl's tests (tests/cpu/fake_esp32.py, imported in place), at the
runner tests' fixed calibration, and ``fake_firmware_dev.FakeSessionRobot`` (the robot firmware's session rules) built on
it. Set MP4_RL_REPO to a checkout of mini_pupper_4_rl."""
import gc
import os
import sys
from pathlib import Path

import pytest

if "MP4_RL_REPO" not in os.environ:
    collect_ignore_glob = ["test_*.py"]          # the tests need the runner's fake servo board: set MP4_RL_REPO
else:
    RL_TESTS = Path(os.environ["MP4_RL_REPO"]) / "tests" / "cpu"
    WORKSHOP = Path(__file__).resolve().parents[2]                  # the workspace's src/
    for path in (Path(__file__).resolve().parents[1], RL_TESTS):
        if str(path) not in sys.path:
            sys.path.insert(0, str(path))

    from fake_esp32 import FakeRobot  # noqa: E402

    from mp4_rl.common.policy import CONTRACT_JSON, Contract  # noqa: E402
    from mp4_rl.deploy.runner import runner as rn  # noqa: E402

    TEST_CONTRACT_JSON = RL_TESTS / "data" / "sku2_contract_test.json"
    C = Contract.load(TEST_CONTRACT_JSON)          # the runner's tests' fixed calibration
    PACKAGED = Contract.load(CONTRACT_JSON)        # mp4_sim v0.2.0's SKU2 contract (the walker's and the bridge's)
    MOUNT = rn.load_mount()[1]


    @pytest.fixture
    def robot(monkeypatch):
        """The fake robot, as the runner's tests build it (robot_helpers.fake_robot): the contract, the mount, the gains."""
        gc.collect()
        monkeypatch.setattr(rn, "HOLD_AFTER_S", 0.2)
        f = FakeRobot(C, MOUNT, rn.IDENTIFIED)
        yield f
        f.close()


    @pytest.fixture
    def session_robot(monkeypatch):
        """The fake robot with the robot firmware's session rules (fake_firmware_dev.py)."""
        from fake_firmware_dev import FakeSessionRobot
        gc.collect()
        monkeypatch.setattr(rn, "HOLD_AFTER_S", 0.2)
        f = FakeSessionRobot(C, MOUNT, rn.IDENTIFIED)
        yield f
        f.close()


    def _core_factory(robot):
        from mini_pupper_4_driver import core as dc
        made = []

        def make(**kw):
            log = []
            kw.setdefault("warm_s", 0.3)
            core = dc.DriverCore(robot.port, contract=C, mount=MOUNT, out=log.append, **kw)
            core.log = log
            made.append(core)
            return core
        return make, made


    def _close_all(made):
        for core in made:
            try:
                core.estop() if core.streaming else None
                core.close()
            except Exception:
                pass


    @pytest.fixture
    def make_core(robot):
        make, made = _core_factory(robot)
        yield make
        _close_all(made)


    @pytest.fixture
    def make_session_core(session_robot):
        make, made = _core_factory(session_robot)
        yield make
        _close_all(made)
