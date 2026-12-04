# SPDX-License-Identifier: Apache-2.0
"""Turns on the spot: the faster rate and the creep, and the clip they reach the policy with (no ROS)."""
import numpy as np
from mini_pupper_4_rl_walker.walker import Walker, shape_turn


def test_spin_raised_to_turn_wz_keeping_sign():
    assert np.allclose(shape_turn((0, 0, 0.6), turn_wz=1.0), (0, 0, 1.0))
    assert np.allclose(shape_turn((0, 0, -0.6), turn_wz=1.0), (0, 0, -1.0))
    assert np.allclose(shape_turn((0, 0, -1.2), turn_wz=1.0), (0, 0, -1.2))      # never slowed


def test_other_commands_unchanged():
    for c in [(0.1, 0, 0.6), (0, 0.05, 0.3), (0, 0, 0.1), (0, 0, 0)]:
        assert np.allclose(shape_turn(c, turn_wz=1.0, creep=0.02), c)


def test_off_by_default():
    assert np.allclose(shape_turn((0, 0, 0.6)), (0, 0, 0.6))


def test_creep_keeps_the_spin_clip():
    vals = (0, 0, -0.6)
    cmd = shape_turn(vals, turn_wz=1.0, creep=0.02)
    assert np.allclose(cmd, (0.02, 0, -1.0))
    assert Walker.is_spin(vals)
    assert np.allclose(Walker.clip_command(cmd, spin=True), (0.02, 0, -1.0))   # decided from the message, before the creep
    assert np.allclose(Walker.clip_command(cmd), (0.02, 0, -0.6))              # from the creeping command it would be a walk


def test_clip():
    assert np.allclose(Walker.clip_command((0, 0, 2.0)), (0, 0, 1.2))
    assert np.allclose(Walker.clip_command((0.1, 0, 2.0)), (0.1, 0, 0.6))


def test_climb_only_when_tilted_and_moving():
    from mini_pupper_4_rl_walker.walker import climb
    c, on = climb((0, 0, 0.6), tilt_deg=8.0, climb_vx=0.12)
    assert on and np.allclose(c, (0.12, 0, 0.6))
    c, on = climb((0.08, 0, 0.2), tilt_deg=8.0, climb_vx=0.12)
    assert on and np.allclose(c, (0.12, 0, 0.2))
    assert not climb((0, 0, 0), tilt_deg=8.0, climb_vx=0.12)[1]          # a stop stays a stop
    assert not climb((0, 0, 0.6), tilt_deg=2.0, climb_vx=0.12)[1]        # flat floor
    assert not climb((0, 0, 0.6), tilt_deg=8.0, climb_vx=0.0)[1]         # off
    assert not climb((-0.08, 0, 0), tilt_deg=8.0, climb_vx=0.12)[1]      # backing up stays backing up
