# SPDX-License-Identifier: Apache-2.0
"""Scoring a run on a flat layout, in plain Python (no ROS, no MuJoCo): used by ``course_run`` during a run and by
off-line tools on a run's recording.

    planar target     reached when the robot's true position is within the target's radius
    goal heading      the target's own, or the direction of travel from the start to the target
    held              the longest stretch (simulated seconds) with the true speed under 0.01 m/s and the yaw rate under
                      0.05 rad/s: the robot standing still, as when the collision monitor holds it at a wall
    wall force        the largest contact force on the walls, and the seconds it was above a threshold
"""
import math

import numpy as np

HELD_V = 0.01       # m/s
HELD_W = 0.05       # rad/s


def within(x: float, y: float, target, radius: float = 0.0) -> bool:
    """target: (x, y, radius, yaw); ``radius`` > 0 overrides the target's."""
    return math.hypot(x - target[0], y - target[1]) < (radius or target[2])


def goal_yaw(start_xy, target, override: float = math.nan) -> float:
    """The goal pose's heading: ``override`` if given, else the target's own, else the direction from the start to it."""
    if not math.isnan(override):
        return float(override)
    if target[3] is not None:
        return float(target[3])
    return math.atan2(target[1] - start_xy[1], target[0] - start_xy[0])


class Held:
    """Feed (t, speed, yaw rate) samples in time order; ``longest`` is the longest still stretch so far (seconds)."""

    def __init__(self, v_max: float = HELD_V, w_max: float = HELD_W):
        self.v_max, self.w_max = v_max, w_max
        self.since = None
        self.longest = 0.0
        self.longest_from = None

    def update(self, t: float, speed: float, yaw_rate: float) -> None:
        if speed < self.v_max and abs(yaw_rate) < self.w_max:
            if self.since is None:
                self.since = t
            if t - self.since > self.longest:
                self.longest, self.longest_from = t - self.since, self.since
        else:
            self.since = None


def yaw_of(qpos: np.ndarray) -> np.ndarray:
    w, x, y, z = qpos[:, 3], qpos[:, 4], qpos[:, 5], qpos[:, 6]
    return np.unwrap(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def held_from_recording(t: np.ndarray, qpos: np.ndarray, t0: float = -math.inf, t1: float = math.inf,
                        v_max: float = HELD_V, w_max: float = HELD_W):
    """(longest still stretch in seconds, when it began) between t0 and t1, from a recording's poses: the speed and
    the yaw rate are differences between samples (about 30 Hz)."""
    yaw = yaw_of(qpos)
    held = Held(v_max, w_max)
    for i in range(1, len(t)):
        if not t0 <= t[i] <= t1:
            continue
        dt = t[i] - t[i - 1]
        if dt <= 0:
            continue
        held.update(float(t[i]), math.hypot(qpos[i, 0] - qpos[i - 1, 0], qpos[i, 1] - qpos[i - 1, 1]) / dt,
                    (yaw[i] - yaw[i - 1]) / dt)
    return held.longest, held.longest_from


def wall_force_stats(t: np.ndarray, force: np.ndarray, threshold: float, t0: float = -math.inf, t1: float = math.inf):
    """(largest force, seconds above the threshold, seconds with any contact) between t0 and t1; ``force`` is one
    value per sample of ``t`` and stands for the time since the sample before."""
    dt = np.diff(t, prepend=t[0])
    sel = (t >= t0) & (t <= t1)
    if not sel.any():
        return 0.0, 0.0, 0.0
    f, dt = force[sel], dt[sel]
    return float(f.max()), float(dt[f > threshold].sum()), float(dt[f > 0].sum())
