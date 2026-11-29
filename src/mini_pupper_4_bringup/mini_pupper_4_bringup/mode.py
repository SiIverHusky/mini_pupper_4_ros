# SPDX-License-Identifier: Apache-2.0
"""Simulation or robot, for every layer: set MP4_MODE=sim (the simulator, its clock) or MP4_MODE=robot (the wall clock)."""
import os


def mode() -> str:
    m = os.environ.get("MP4_MODE", "sim")
    if m not in ("sim", "robot"):
        raise RuntimeError(f"MP4_MODE must be sim or robot, not {m!r}")
    return m


def use_sim_time() -> bool:
    return mode() == "sim"


GAITS = {"rl": "rl", "classic": "stanford"}     # the gait names used here -> the locomotion nodes' own names
