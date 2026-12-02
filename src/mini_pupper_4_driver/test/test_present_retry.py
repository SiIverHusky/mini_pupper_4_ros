# SPDX-License-Identifier: Apache-2.0
"""The joint reading before arming: the median of a few frames; one noisy frame passes, a wide spread is reported."""
import numpy as np
import pytest

from mini_pupper_4_driver import core
from mp4_rl.deploy.mp4link.link import LinkError
from mp4_rl.deploy.runner import runner as rn


class Frames:
    """A link that hands out STATE frames whose first servo reads the given positions in turn."""

    def __init__(self, first_servo_dd):
        self.vals = list(first_servo_dd)
        self.i = 0

    def wait_state(self, _timeout):
        v = self.vals[self.i % len(self.vals)]
        self.i += 1
        pos = np.full(12, 1550, dtype=np.int16)
        pos[0] = v
        return type("S", (), {"boards": 0x0F, "pos_dd": pos, "fresh": 0xFFF, "tick": self.i})()


@pytest.fixture(autouse=True)
def plain_positions(monkeypatch):
    monkeypatch.setattr(core, "position", lambda st: np.asarray(st.pos_dd, dtype=float))
    monkeypatch.setattr(core.time, "sleep", lambda _s: None)


def test_one_noisy_frame_is_ignored_by_the_median(monkeypatch):
    notes = []
    monkeypatch.setattr(core, "present_note", notes.append)
    got = core.present(Frames([1550, 1550, 1579, 1550, 1550]))        # one frame 2.9 deg off, as on the robot
    assert got[0] == 1550 and not notes


def test_a_spread_above_5_deg_is_reported_and_passes(monkeypatch):
    notes = []
    monkeypatch.setattr(core, "present_note", notes.append)
    got = core.present(Frames([1550, 1550, 1620, 1550, 1550]))
    assert got[0] == 1550 and len(notes) == 1 and "7.0 deg" in notes[0]


def test_a_wide_spread_is_reported_and_never_refused(monkeypatch):
    notes = []
    monkeypatch.setattr(core, "present_note", notes.append)
    got = core.present(Frames([1550, 1550, 1670, 1550, 1550]))
    assert got[0] == 1550 and len(notes) == 1 and "12.0 deg" in notes[0]


def test_a_median_outside_the_servo_range_is_refused_on_every_try():
    link = Frames([50, 50, 50, 50, 50])
    with pytest.raises(LinkError, match="implausible positions"):
        core.present(link)
    assert link.i == core.PRESENT_TRIES * core.PRESENT_FRAMES


def test_other_link_errors_are_not_retried(monkeypatch):
    calls = []

    def once(_link):
        calls.append(1)
        raise LinkError("no fresh feedback from every board")
    monkeypatch.setattr(core, "_present_once", once)
    with pytest.raises(LinkError):
        core.present(None)
    assert len(calls) == 1


def test_the_runner_uses_the_same_call():
    assert rn.present is core.present
