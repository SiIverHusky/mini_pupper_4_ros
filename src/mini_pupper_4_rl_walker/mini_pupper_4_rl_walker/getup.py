# SPDX-License-Identifier: Apache-2.0
"""Walking, falling and getting up, without ROS: the robot runner's switching between the walking and the get-up policy.

The rules and constants are those of the Raspberry Pi runner in ``mini_pupper_4_rl`` (``mp4_rl.deploy.runner``:
``runner.Runner.loop`` and ``estimators``), imported from it rather than copied:

- the tilt: the runner's complementary filter (``GravityFilter``: the gyro integrated, the accelerometer pulling with
  a 1 s time constant, gated near 1 g), fed every IMU sample;
- a fall (``FallDetector``, while walking only): the filtered tilt over 60 degrees for 0.3 s, or over 45 degrees with
  the gyro over 2 rad/s;
- the get-up: the get-up policy's decoder is seeded from the measured pose and the velocity filter restarted; its
  observation is one frame (no history) with the phase clock (phi, sin 2 pi phi, cos 2 pi phi), where phi is the time
  since the clock's start divided by the policy's ``getup_phase_s`` (4 s), held at 1;
- a retry: the clock restarts when it has been at its end for 1 s and the tilt is still over 45 degrees;
- the hand-back to the walker: tilt under 12 degrees, gyro under 0.8 rad/s and the joints within 10 degrees rms of the
  calibrated stand, for 25 steps; the walker's decoder is seeded from the measured pose and its history and the
  velocity filter restarted;
- giving up: 20 s in one get-up, or a fall after 10 get-ups (the runner's defaults for ``--getup-timeout`` and
  ``--getup-max``). The runner then turns the servos off; here the robot holds its last targets (``step`` returns None).

Differences from the runner: no serial link (no firmware echo or link watch), the IMU at its topic's rate (100 Hz in
the simulator and from the robot driver), times from the IMU stamps and the ROS clock, no heading loop (the turn comes from
cmd_vel), and gravity in the observations from the IMU message's orientation, as the walker uses it.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from mp4_rl.common import policy as P
from mp4_rl.common.policy_file import NumpyPolicy
from mp4_rl.deploy.runner import checks, runner as rn
from mp4_rl.deploy.runner.estimators import FallDetector, GravityFilter, getup_phase

from .walker import Walker

GETUP_TIMEOUT_S = 20.0          # the runner's --getup-timeout default
GETUP_MAX = 10                  # the runner's --getup-max default
PHASE_RESTART_S = 1.0           # the runner's --getup-phase-restart default
G_MPS2 = 9.80665                # m/s^2 per g (the runner's accelerometer is in mg)

WALK, GETUP, LIMP = "walk", "getup", "limp"


class GetupPolicy:
    def __init__(self, policy_dir: str, contract):
        self.policy = NumpyPolicy(Path(policy_dir) / "policy.npz")
        meta = self.policy.meta
        if P.policy_kind(meta) != "getup":
            raise ValueError(f"{policy_dir}: not a get-up policy")
        if int(meta.get("history", 0) or 0):
            raise ValueError(f"{policy_dir}: a get-up policy with a history (this node feeds one frame)")
        self.phase_s = float(meta.get("getup_phase_s") or 0.0)
        if self.phase_s <= 0:
            raise ValueError(f"{policy_dir}: no phase clock (meta getup_phase_s)")
        _, self.contract_path, refusal = rn.policy_calibration(policy_dir, meta)
        refusal = refusal or P.calibration_refusal(meta, contract)
        if refusal:
            raise ValueError(refusal)
        self.decoder = P.ActionDecoder(contract, self.policy.scale, band_deg=P.policy_band_deg(meta),
                                       bounds=P.policy_bounds(meta),
                                       stand_offset_abd_deg=P.policy_stand_offset_deg(meta),
                                       filter_alpha=P.policy_filter_alpha(meta))


class Locomotion:
    """``push_joints`` every joint sample (5 ms), ``push_imu`` every IMU sample, ``step`` every 20 ms. ``state()``:
    standing, walking, fallen (lying: the filtered tilt over 60 deg in a get-up, or given up) or getting_up."""

    def __init__(self, walker_dir: str, getup_dir: str, timeout_s: float = GETUP_TIMEOUT_S,
                 max_getups: int = GETUP_MAX, phase_restart_s: float = PHASE_RESTART_S, log=print):
        self.walker = Walker(walker_dir)
        self.getup = GetupPolicy(getup_dir, self.walker.c)
        refusal = checks.pair_calibration_refusal(self.walker.contract_path, self.getup.contract_path)
        if refusal:
            raise ValueError(refusal)
        self.timeout_s, self.max_getups, self.phase_restart_s = float(timeout_s), int(max_getups), float(phase_restart_s)
        self.log = log
        self.gf = GravityFilter()
        self.fall = FallDetector()
        self.mode = WALK
        self.tilt = float("nan")
        self.gyro_norm = 0.0
        self.t_imu = None
        self.getups: list[dict] = []
        self.hb_run = 0
        self.t_entry = self.t_phase = None
        self.cmd_nonzero = False

    # ------------------------------------------------------------------ inputs
    def push_joints(self, q12):
        self.walker.push_joints(q12)

    def push_imu(self, gyro, acc_mps2, t: float):
        """One IMU sample: gyro (rad/s, body frame), accelerometer (m/s^2, body frame, +g up at rest), time (s)."""
        dt = 0.01 if self.t_imu is None else min(max(t - self.t_imu, 0.0), 0.1)
        self.t_imu = t
        gyro = np.asarray(gyro, dtype=float)
        self.tilt = self.gf.update(gyro, np.asarray(acc_mps2, dtype=float) * (1000.0 / G_MPS2), dt)
        self.gyro_norm = float(np.linalg.norm(gyro))
        if self.mode == WALK and math.isfinite(self.tilt):
            self.fall.update(self.tilt, self.gyro_norm, t)

    # ------------------------------------------------------------------ the step
    def _restart_inputs(self, pos):
        w = self.walker
        w.velocity.reset()
        w.velocity.push(pos)

    def rms_deg(self) -> float:
        pos = self.walker.latest
        return math.degrees(float(np.sqrt(np.mean(pos ** 2))))

    def step(self, gyro, gravity, cmd, t: float, spin=None):
        """One 20 ms decision at time ``t``: joint targets (URDF convention), or None (given up: hold)."""
        w = self.walker
        if w.latest is None:
            return w.stand_targets()
        pos = w.latest.copy()                       # servo space minus the calibrated stand
        if self.mode == WALK and self.fall.fallen:                                # walk -> get-up
            if len(self.getups) >= self.max_getups:
                self.mode = LIMP
                self.log(f"fall {len(self.getups) + 1} ({self.fall.trigger}): {self.max_getups} get-ups reached, giving up")
                return None
            self.getups.append({"n": len(self.getups) + 1, "t": t, "trigger": self.fall.trigger, "tilt_deg": self.tilt,
                                "restarts": []})
            self.log(f"fall ({self.fall.trigger}, tilt {self.tilt:.0f} deg): GETUP {len(self.getups)}")
            self.mode = GETUP
            self._restart_inputs(pos)
            self.getup.decoder.reset(pos)
            self.t_entry = self.t_phase = t
            self.hb_run = 0
        elif self.mode == GETUP:
            ev = self.getups[-1]
            ok = self.tilt < rn.HANDBACK_TILT_DEG and self.gyro_norm < rn.HANDBACK_GYRO and self.rms_deg() < rn.HANDBACK_RMS_DEG
            self.hb_run = self.hb_run + 1 if ok else 0
            t_in = t - self.t_entry
            if self.hb_run >= rn.HANDBACK_STEPS:                                  # get-up -> walk
                ev.update(end="hand-back", t_end=t, seconds=t_in)
                self.log(f"hand-back after {t_in:.2f} s in GETUP {ev['n']}")
                self.mode = WALK
                self.fall.reset()
                self._restart_inputs(pos)
                w.decoder.reset(pos)
                w.history.reset()
            elif t_in > self.timeout_s:
                ev.update(end="timeout", t_end=t, seconds=t_in)
                self.mode = LIMP
                self.log(f"get-up: not up after {self.timeout_s:g} s, giving up")
                return None
            elif self.phase_restart_s > 0:
                if (t - self.t_phase >= self.getup.phase_s + self.phase_restart_s - 1e-9
                        and self.tilt > rn.PHASE_RESTART_TILT_DEG):
                    self.t_phase = t
                    ev["restarts"].append(t)
                    self.log(f"GETUP {ev['n']}: phase restarted after {t_in:.2f} s (tilt {self.tilt:.0f} deg)")
        elif self.mode == LIMP:
            return None
        if self.mode == WALK:
            self.cmd_nonzero = bool(np.abs(np.asarray(cmd, dtype=float)).max() > 1e-3)
            return w.step(gyro, gravity, cmd, spin)
        g = self.getup
        obs = P.assemble_observation(np.asarray(gyro, float), np.asarray(gravity, float),
                                     getup_phase(t - self.t_phase, g.phase_s), pos - g.decoder.obs_offset,
                                     w.velocity.velocity(), g.decoder.prev_action)
        raw = np.asarray(g.policy(obs), dtype=float)
        if not np.all(np.isfinite(raw)):
            raise RuntimeError("get-up policy: non-finite action")
        return w.to_joint(g.decoder(raw)["rel"] + w.stand)

    def state(self) -> str:
        if self.mode == LIMP:
            return "fallen"
        if self.mode == GETUP:
            return "fallen" if self.tilt > rn.FALL_TILT_DEG else "getting_up"
        return "walking" if self.cmd_nonzero else "standing"
