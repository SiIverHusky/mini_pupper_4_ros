# SPDX-License-Identifier: Apache-2.0
import math

from mini_pupper_4_bringup.behavior_footprint import TiltGate, tilt_deg


def quat_pitch(deg):
    h = math.radians(deg) / 2
    return math.cos(h), 0.0, math.sin(h), 0.0


def test_tilt_deg():
    assert abs(tilt_deg(1, 0, 0, 0)) < 1e-9
    assert abs(tilt_deg(*quat_pitch(12.0)) - 12.0) < 1e-6


def test_gate_needs_a_mean_over_the_limit_and_holds():
    g = TiltGate(9.0, 1.0, 5.0)
    t = 0.0
    for _ in range(100):            # level, with the gait's rocking: a 0.3 s spike to 15 deg keeps the 1 s mean under 9
        t += 0.01
        g.push(t, 15.0 if 0.5 < t < 0.8 else 2.0)
    assert not g.tilted(t)
    for _ in range(150):            # 1.5 s at 12 deg: tilted
        t += 0.01
        g.push(t, 12.0)
    assert g.tilted(t)
    t_off = t
    for _ in range(400):            # level again: tilted for 5 s after the mean last exceeded 9
        t += 0.01
        g.push(t, 1.0)
    assert g.tilted(t)
    for _ in range(300):
        t += 0.01
        g.push(t, 1.0)
    assert not g.tilted(t) and t - t_off > 5.0
