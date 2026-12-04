# SPDX-License-Identifier: Apache-2.0
"""The stall rule on made-up scans: walking toward a wall is not a stall; walking in place is, after window + hold; it
clears when the range changes or the forward walk stops; turning is never one."""
import math

from mini_pupper_4_bringup.stall_watch import StallWatch, ahead_range


def run(w, ranges, vx=0.1, wz=0.0, walking=True, dt=0.1, t0=0.0):
    events = []
    for i, r in enumerate(ranges):
        ev = w.update(t0 + i * dt, r, vx, wz, walking)
        if ev:
            events.append((round(t0 + i * dt, 1), ev))
    return events


def test_walking_toward_a_wall_is_no_stall():
    assert run(StallWatch(), [1.2 - 0.005 * i for i in range(150)]) == []      # 5 cm/s for 15 s


def test_walking_in_place_is_a_stall_after_window_and_hold():
    ev = run(StallWatch(), [0.59 + 0.003 * math.sin(i) for i in range(150)])
    assert ev and ev[0][1] == "stall" and 7.5 <= ev[0][0] <= 8.5     # 5 s window + 3 s hold


def test_turning_and_backing_are_no_stall():
    assert run(StallWatch(), [0.59] * 150, wz=0.6) == []
    assert run(StallWatch(), [0.59] * 150, vx=-0.08) == []


def test_clears_when_the_range_changes_or_the_walk_stops():
    w = StallWatch()
    assert run(w, [0.59] * 100)[-1][1] == "stall"
    assert run(w, [0.59, 0.59, 0.64], t0=10.0) == [(10.2, "clear")]   # backed up 5 cm
    w = StallWatch()
    run(w, [0.59] * 100)
    assert run(w, [0.59] * 30, vx=0.0, t0=10.0)[-1][1] == "clear"     # no forward walk for 2 s


def test_ahead_range_reads_the_beams_around_the_given_angle():
    n = 500
    ranges = [5.0] * n
    for i in range(n):
        if abs(i * 2 * math.pi / n - math.pi / 2) < math.radians(6):
            ranges[i] = 0.42
    assert abs(ahead_range(ranges, 0.0, 2 * math.pi / n, math.pi / 2) - 0.42) < 1e-9
    assert ahead_range([math.inf] * n, 0.0, 2 * math.pi / n, math.pi / 2) is None
