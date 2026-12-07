# SPDX-License-Identifier: Apache-2.0
"""The SKU2 walking policy from mini_pupper_4_rl, run the same way as on the robot. This module does not use ROS.

Inputs every 5 ms: the 12 joint angles (URDF convention, per leg: hip, upper, lower). Every 20 ms: the gyro (rad/s,
body frame), gravity in the body frame (a unit vector pointing down) and the command (vx, vy, wz). Output: 12 joint
targets (URDF convention). The policy arithmetic is ``mini_pupper_4_rl``'s numpy reference (``mp4_rl.common.policy``),
the same code that the robot's runner and ``play.py`` of the Mini Pupper RL tutorial use. The knee's servo angle is
converted through the rod (``tendon_coefs``) in both directions.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
from mp4_rl.common import policy as P
from mp4_rl.common.policy_file import NumpyPolicy
from mp4_rl.deploy.runner import runner as rn

LEGS = ("FR", "FL", "RR", "RL")
VX_MAX, WZ_MAX = 0.12, 0.6        # the walker's trained command range while walking (config.json)
SPIN_WZ_MAX = 1.2                 # a turn on the spot (vx = vy = 0): trained up to 2.0 rad/s (config.json spin_wz_max)
VY_MAX = 0.08                     # not in config.json: the sideways limit used with Nav2, inside the trained range


def shape_turn(cmd, turn_wz=0.0, creep=0.0):
    """A turn on the spot (|wz| >= 0.2, no forward or sideways speed) sent at least ``turn_wz`` fast, with ``creep`` m/s
    forward added. Other commands pass unchanged."""
    vx, vy, wz = (float(v) for v in cmd)
    if abs(vx) < 0.01 and abs(vy) < 0.01 and abs(wz) >= 0.2:
        wz = float(np.copysign(max(abs(wz), turn_wz), wz))
        vx = creep or vx
    return np.array([vx, vy, wz])


def climb(cmd, tilt_deg, climb_vx=0.0, tilt_min_deg=5.0):
    """On an obstacle (body tilted more than ``tilt_min_deg``), any nonzero command walks forward at least ``climb_vx``
    m/s, keeping its turn: a turn on the spot doesn't get a robot over a step. Backing up stays backing up.
    Returns (command, climbing)."""
    vx, vy, wz = (float(v) for v in cmd)
    if climb_vx and tilt_deg > tilt_min_deg and vx > -1e-3 and (abs(vx) > 1e-3 or abs(vy) > 1e-3 or abs(wz) > 1e-3):
        return np.array([max(vx, climb_vx), vy, wz]), True
    return np.array([vx, vy, wz]), False


class Walker:
    def __init__(self, policy_dir: str):
        self.policy = NumpyPolicy(Path(policy_dir) / "policy.npz")
        meta = self.policy.meta
        if P.policy_kind(meta) != "walk":
            raise ValueError(f"{policy_dir}: not a walking policy")
        # The robot's calibration travels with the policy: its folder's *_contract.json, as on the Pi runner.
        self.c, self.contract_path, refusal = rn.policy_calibration(policy_dir, meta)
        refusal = refusal or P.calibration_refusal(meta, self.c)
        if refusal:
            raise ValueError(refusal)
        self.decoder = P.ActionDecoder(self.c, self.policy.scale, band_deg=P.policy_band_deg(meta),
                                       bounds=P.policy_bounds(meta),
                                       stand_offset_abd_deg=P.policy_stand_offset_deg(meta),
                                       filter_alpha=P.policy_filter_alpha(meta))
        self.stand = np.asarray(self.c.stand_rel_rad, dtype=float)
        coefs = self.c.meta["tendon_coefs"]
        self.knee = np.array([[coefs[g][f"{g}_thigh"], coefs[g][f"{g}_calf"]] for g in LEGS])
        self.history_len = int(meta.get("history") or 1)
        self.reset()

    def reset(self):
        self.decoder.reset()
        self.history = P.HistoryStacker(self.history_len)
        self.velocity = P.VelocityFilter()
        self.latest = None

    # Joint space (URDF) <-> servo space (hip, thigh, knee drive).
    def to_servo(self, q12):
        q = np.asarray(q12, dtype=float).reshape(4, 3).copy()
        q[:, 2] = (q[:, 1:] * self.knee).sum(1)
        return q.ravel()

    def to_joint(self, s12):
        s = np.asarray(s12, dtype=float).reshape(4, 3).copy()
        s[:, 2] = (s[:, 2] - self.knee[:, 0] * s[:, 1]) / self.knee[:, 1]
        return s.ravel()

    def push_joints(self, q12):
        """A 5 ms sample of the joint angles."""
        rel = self.to_servo(q12) - self.stand
        self.latest = rel
        self.velocity.push(rel)

    def stand_targets(self):
        return self.to_joint(self.decoder.physical(np.zeros(12)) + self.stand)

    @staticmethod
    def is_spin(cmd):
        """A turn on the spot: no forward or sideways speed."""
        return abs(float(cmd[0])) < 0.01 and abs(float(cmd[1])) < 0.01

    @staticmethod
    def clip_command(cmd, spin=None, vx_max=VX_MAX):
        """Clip to the trained range; ``spin`` (default: from ``cmd``) allows the faster turns on the spot; ``vx_max``
        a faster forward walk (a short burst at an obstacle: the walker was trained to 0.20 m/s on flat and rough ground,
        to 0.12 on stairs)."""
        vx, vy, wz = (float(v) for v in cmd)
        spin = Walker.is_spin(cmd) if spin is None else spin
        w = SPIN_WZ_MAX if spin else WZ_MAX
        return np.array([np.clip(vx, -VX_MAX, vx_max), np.clip(vy, -VY_MAX, VY_MAX), np.clip(wz, -w, w)])

    def step(self, gyro, gravity, cmd, spin=None):
        """One 20 ms decision: joint targets (URDF convention)."""
        if self.latest is None:
            return self.stand_targets()
        obs = P.assemble_observation(np.asarray(gyro, float), np.asarray(gravity, float),
                                     self.clip_command(cmd, spin, getattr(self, "vx_max", VX_MAX)),
                                     self.latest - self.decoder.obs_offset, self.velocity.velocity(),
                                     self.decoder.prev_action)
        action = self.policy(self.history(obs))
        return self.to_joint(self.decoder(action)["rel"] + self.stand)
