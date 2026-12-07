# SPDX-License-Identifier: Apache-2.0
"""Scans with a varying beam count become scans of one fixed count and fixed directions."""
import math

import numpy as np
from sensor_msgs.msg import LaserScan
from mini_pupper_4_mujoco.scan_tilt_filter import resample


def scan(n, wall_at_deg=90.0):
    m = LaserScan()
    m.angle_min, m.angle_max = 0.0, 2 * math.pi
    m.angle_increment = 2 * math.pi / (n - 1)
    m.scan_time = 0.1
    a = np.arange(n) * m.angle_increment
    r = np.full(n, 2.0)
    r[np.abs(np.degrees(a) - wall_at_deg) < 5] = 0.3
    m.ranges = r.tolist()
    return m


def test_fixed_count_and_directions():
    out = []
    for n in (500, 501, 502, 503, 504):
        m = scan(n)
        resample(m, 500)
        assert len(m.ranges) == 500 and m.angle_min == 0.0
        assert math.isclose(m.angle_increment, 2 * math.pi / 500)
        out.append(np.asarray(m.ranges))
    for r in out:                      # the near wall stays where it was, whatever the input count
        near = np.degrees(np.flatnonzero(r < 1.0) * 2 * math.pi / 500)
        assert near.min() > 84 and near.max() < 96
