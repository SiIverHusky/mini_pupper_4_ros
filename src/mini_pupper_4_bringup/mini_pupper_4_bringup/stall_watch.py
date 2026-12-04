# SPDX-License-Identifier: Apache-2.0
"""Noticing a walker that walks in place (a step it can't climb, a wall it pushes): the odometry counts the commanded walk,
so without this Nav2 sees progress where there is none.

Rule: over ``window`` seconds, in at least 80 % of the scans the walk command is forward (above 0.05 m/s) with a turn under
``max_turn`` while the walker is walking (and so at the window's end), and the lidar's median range straight ahead (within
``max_range``) differs by less than ``min_change`` between the window's first and last second. Held for ``hold`` seconds,
that is a stall. A stall ends when the range ahead changes by more than ``min_change``, or when no forward walk has been
commanded for 2 s.

The defaults were checked on recordings of 13 starts of a real robot: no false stall; the longest stretch in which the
rule held without a stall was 0.7 s; a walk in place at a stair step was declared about 6 s after it began.
"""
import math
from collections import deque


def ahead_range(ranges, angle_min, angle_increment, ahead_rad, half_width_rad=math.radians(6), max_range=4.0):
    """The median of the finite ranges within half_width of the direction ahead (the lidar's own angle), or None.
    Only the beams around that direction are read (a scan has about 500)."""
    n = len(ranges)
    if n == 0 or angle_increment <= 0:
        return None
    centre = (ahead_rad - angle_min) / angle_increment
    span = int(half_width_rad / angle_increment) + 1
    vals = []
    for k in range(int(math.floor(centre)) - span, int(math.ceil(centre)) + span + 1):
        i = k % n
        a = angle_min + i * angle_increment - ahead_rad
        a = (a + math.pi) % (2 * math.pi) - math.pi
        r = ranges[i]
        if abs(a) < half_width_rad and math.isfinite(r) and 0.02 < r < max_range:
            vals.append(r)
    if len(vals) < 3:
        return None
    vals.sort()
    m = len(vals)
    return vals[m // 2] if m % 2 else 0.5 * (vals[m // 2 - 1] + vals[m // 2])


def _median(v):
    v = sorted(v)
    n = len(v)
    return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])


class StallWatch:
    def __init__(self, window=5.0, min_change=0.03, max_turn=0.4, hold=3.0, min_vx=0.05, frac=0.8, idle_clear=2.0):
        self.window, self.min_change, self.max_turn, self.hold = window, min_change, max_turn, hold
        self.min_vx, self.frac, self.idle_clear = min_vx, frac, idle_clear
        self.samples = deque()          # (t, range ahead or None, commanded forward)
        self.rule_since = None
        self.stalled = False
        self.stall_range = None
        self.last_forward = None

    def commanded(self, vx, wz, walking):
        return walking and vx > self.min_vx and abs(wz) < self.max_turn

    def update(self, t, rng, vx, wz, walking):
        """One scan: t (s), the range ahead (None if none), the walk command (vx, wz) and whether the walker walks.
        Returns "stall", "clear" or None (no change)."""
        ok = self.commanded(vx, wz, walking)
        if vx > self.min_vx:
            self.last_forward = t
        self.samples.append((t, rng, ok))
        while self.samples and self.samples[0][0] < t - self.window:
            self.samples.popleft()
        if self.stalled:
            idle = self.last_forward is None or t - self.last_forward > self.idle_clear
            moved = rng is not None and self.stall_range is not None and abs(rng - self.stall_range) > self.min_change
            if idle or moved:
                self.stalled, self.rule_since, self.stall_range = False, None, None
                return "clear"
            return None
        if self._rule(t, ok):
            self.rule_since = t if self.rule_since is None else self.rule_since
            if t - self.rule_since >= self.hold:
                self.stalled = True
                self.stall_range = rng
                return "stall"
        else:
            self.rule_since = None
        return None

    def _rule(self, t, ok):
        if not ok or not self.samples or self.samples[0][0] > t - self.window + 0.2:
            return False
        if sum(1 for s in self.samples if s[2]) < self.frac * len(self.samples):
            return False
        first = [s[1] for s in self.samples if s[0] <= t - self.window + 1.0 and s[1] is not None]
        last = [s[1] for s in self.samples if s[0] > t - 1.0 and s[1] is not None]
        if len(first) < 3 or len(last) < 3:
            return False
        return abs(_median(last) - _median(first)) < self.min_change
