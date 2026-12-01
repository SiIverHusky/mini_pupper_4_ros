# SPDX-License-Identifier: Apache-2.0
"""The core of a ROS 2 driver for the Mini Pupper 4 SKU2 (Raspberry Pi 5 + ESP32 servo board), without ROS.

It makes the robot look like the MuJoCo bridge (``mini_pupper_4_mujoco/bridge_node.py``): joint angles in URDF radians
(``JOINT_NAMES``, the bridge's ``sim.JOINT_NAMES`` order), the IMU in the body frame, and joint targets by name. It
wraps the robot runner of ``mini_pupper_4_rl`` (``mp4_rl.deploy``): the link, the preflight, the gyro bias, arming,
the stand ramp, the safe end and the firmware-state watch are the runner's own code, imported, not copied.

Modes
  ``start(publish_only=True)``: the link is opened and read; nothing is ever sent but read requests (offsets, gains).
      No SET_ALL, no arming, no gain writes, no get-up probe.
  ``start(publish_only=False)``: the get-up probe (below), ``Runner.preflight`` (latched fault, range flag, IMU, gains
      written and read back, offsets against the contract with the 1 deg refusal), the gyro bias (1 s still,
      ``Runner.measure_gyro_bias``), a 1 s ramp from the measured pose to the contract's stand (its first frame arms),
      then one SET_ALL per STATE frame with the latest target (cap 2000 mA, ``Runner.send``), each followed by
      ``Runner.watch`` (link, the firmware armed since the driver's ARM, IMU validity).

Targets (``set_targets``): joint radians by name; unknown names are ignored and a missing joint keeps its LAST TARGET
(not the measured angle, as the bridge does). Each frame: joint -> servo through the knee rod -> the exact inverse of
``Contract.rel_from_dd`` -> dd (rounded), at most ``step_clamp_deg`` from the last sent target, then the runner's track-end
check (``checks.target_refusal``) and ``Runner.send``'s clip.

Stops. Trajectories absent ``traj_timeout_s`` (0.5 s; before the first one, ``first_traj_timeout_s``), ``stop()``, a STATE
gap (25 ms), an invalid IMU frame, a non-finite target: graceful (``Runner.safe_end``: ramp to the stand, hold, disarm),
except in a get-up: limp. The firmware not armed, a failed target check, the get-up rules, an exception: limp at once.
``estop()``: limp now (DISARM frame, then IDLE), and no frame after it.

The get-up (``set_locomotion_state``, the walker's ``locomotion/state``). The get-up flag is on while the latest state is
``getting_up`` or ``fallen`` (the walker reports ``fallen`` in the get-up's lying phase and after it gives up) and at
most ``state_fresh_s`` old; it is held through a gap in the state messages up to ``state_lost_s``, after which the
driver goes limp. While on, every SET_ALL carries SA_GETUP (``Runner.mode = MODE_GETUP``); the firmware must echo
ST_GETUP (the runner's 0.2 s rule, else limp and the get-up is disabled); ``getup_cap_s`` (20 s) in one get-up: limp.
A walker that gives up publishes ``fallen`` and no more trajectories: the trajectory timeout in a get-up is limp.
The probe: before arming, one disarmed frame (enable 0, cap 0, SA_DISARM | SA_GETUP, never SA_ARM) and one without the
bit. No ST_GETUP in reply (a firmware without the get-up mode): the get-up is disabled and reported, no further frame
carries SA_GETUP, and a get-up request goes limp at once (the walking guard would trip with a lying robot).

``link.record`` is a ``RollingRecord``: absolute indices (``len`` counts every frame ever recorded, ``rec[i:]`` takes
absolute ``i``) as the runner's ``_rec_i`` and ``feed_imu`` need, while only the last ``keep_frames`` are held.
"""
from __future__ import annotations

import collections
import gc
import math
import threading
import time
from dataclasses import dataclass
from types import SimpleNamespace

import numpy as np

from mp4_rl.common.policy import DD0, Contract, contract_tendon_coefs
from mp4_rl.deploy.mp4link import protocol as p
from mp4_rl.deploy.mp4link.cli import GAINS, PWM_SCALE, PWM_SCALE_TOL, present, read_offsets
from mp4_rl.deploy.mp4link.link import DEFAULT_BAUD, DEFAULT_PORT, Link, LinkError
from mp4_rl.deploy.runner import runner as rn
from mp4_rl.deploy.runner.checks import target_refusal
from mp4_rl.deploy.runner.estimators import DEG, GravityFilter, ObservationBuilder, imu_valid
from mp4_rl.deploy.runner.feedback import position

# The bridge's order (sim.JOINT_NAMES): FR, FL, RR, RL x hip, upper, lower = the servo order.
_URDF_LEG = {"FR": "front_right", "FL": "front_left", "RR": "back_right", "RL": "back_left"}
JOINT_NAMES = [f"{_URDF_LEG[g]}_{j}" for g in ("FR", "FL", "RR", "RL")
               for j in ("hip_joint", "leg_upper_joint", "leg_lower_joint")]
G_MPS2 = 9.80665
GETUP_STATES = ("getting_up", "fallen")
_NO_BOUNDS = SimpleNamespace(bounds=None)          # target_refusal's track-end check alone (no policy bounds here)


class Refused(RuntimeError):
    """Arming refused or failed before streaming (nothing is armed afterwards)."""


# ---------------------------------------------------------------------------------------------------- the record
class RollingRecord:
    """A list-like record of STATE frames with absolute indices, keeping the last ``keep`` (at least).

    ``len(r)`` is the number of frames ever appended; ``r[i:]`` (and ``r[i:j]``) take absolute indices; ``iter(r)`` and
    ``list(r)`` give the frames held. A slice starting before the oldest frame held returns what is held and counts the
    missed frames in ``lost``. Appends and reads are thread-safe."""

    def __init__(self, keep: int = 4000):
        self.keep = max(1, int(keep))
        self._items: list = []
        self._base = 0                  # absolute index of _items[0]
        self._lock = threading.Lock()
        self.lost = 0

    def append(self, x) -> None:
        with self._lock:
            self._items.append(x)
            if len(self._items) >= 2 * self.keep:
                cut = len(self._items) - self.keep
                del self._items[:cut]
                self._base += cut

    def __len__(self) -> int:
        with self._lock:
            return self._base + len(self._items)

    def __bool__(self) -> bool:
        return True

    @property
    def dropped(self) -> int:
        with self._lock:
            return self._base

    def since(self, i: int) -> tuple[list, int]:
        """(the frames from absolute index ``i``, the next index), atomically."""
        with self._lock:
            n = self._base + len(self._items)
            start = max(int(i), self._base)
            if i < self._base:
                self.lost += self._base - int(i)
            return self._items[start - self._base:], n

    def __getitem__(self, k):
        with self._lock:
            n = self._base + len(self._items)
            if isinstance(k, slice):
                start, stop, step = k.indices(n)
                if step != 1:
                    raise ValueError("RollingRecord: step slices are not supported")
                if start < self._base:
                    self.lost += self._base - start
                    start = self._base
                stop = max(stop, start)
                return self._items[start - self._base:stop - self._base]
            k = int(k)
            if k < 0:
                k += n
            if not self._base <= k < n:
                raise IndexError("RollingRecord: index %d not held (held %d..%d)" % (k, self._base, n - 1))
            return self._items[k - self._base]

    def __iter__(self):
        with self._lock:
            return iter(list(self._items))


# ---------------------------------------------------------------------------------------------------- conversions
class JointMap:
    """URDF joint radians <-> servo coordinates <-> dd, for one contract.

    Servo coordinates per leg: abduction, thigh, knee drive (``knee_drive = k_th * thigh + k_calf * calf``, the contract's
    ``tendon_coefs``; walker.py ``to_servo`` / ``to_joint``). ``rel`` = servo coordinates - ``stand_rel_rad``. dd from rel:
    the exact inverse of ``Contract.rel_from_dd`` (not ``quantise_rel``, which re-truncates a tick-exact target)."""

    def __init__(self, contract: Contract):
        self.c = contract
        self.knee = contract_tendon_coefs(contract)            # (4, 2): thigh, calf
        self.stand = np.asarray(contract.stand_rel_rad, dtype=float)

    def to_servo(self, q12) -> np.ndarray:
        q = np.asarray(q12, dtype=float).reshape(4, 3).copy()
        q[:, 2] = (q[:, 1:] * self.knee).sum(1)
        return q.ravel()

    def to_joint(self, s12) -> np.ndarray:
        """Linear (no offset): also turns servo-coordinate velocities into joint velocities."""
        s = np.asarray(s12, dtype=float).reshape(4, 3).copy()
        s[:, 2] = (s[:, 2] - self.knee[:, 0] * s[:, 1]) / self.knee[:, 1]
        return s.ravel()

    def joint_from_rel(self, rel) -> np.ndarray:
        return self.to_joint(np.asarray(rel, dtype=float) + self.stand)

    def joint_from_dd(self, dd) -> np.ndarray:
        return self.joint_from_rel(self.c.rel_from_dd(dd))

    def rel_from_joint(self, q) -> np.ndarray:
        return self.to_servo(q) - self.stand

    def dd_exact(self, q) -> np.ndarray:
        """The dd whose ``rel_from_dd`` is this pose, unrounded."""
        return DD0 - 10.0 * (self.c.servo_deg_from_rel(self.rel_from_joint(q)) + self.c.offsets_deg)

    def dd_from_joint(self, q) -> np.ndarray:
        """Rounded to whole dd, as floats (a non-finite joint stays non-finite: ``Runner.send`` stops on it)."""
        return np.rint(self.dd_exact(q))


def quaternion_from_gravity(g_down, yaw: float) -> tuple[float, float, float, float]:
    """(w, x, y, z): roll and pitch from gravity's direction in the body frame (pointing down), yaw given; the bridge's
    ``estimated_attitude`` maths (``bridge_node.py``)."""
    d = np.asarray(g_down, dtype=float)
    pitch = math.asin(max(-1.0, min(1.0, float(d[0]))))
    roll = math.atan2(-float(d[1]), -float(d[2]))
    cr, sr, cp, sp = math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


@dataclass
class DriverState:
    """The newest STATE frame, converted. Times are ``time.monotonic()`` at the host's receipt (``State.t_rx``)."""
    tick: int
    seq: int
    stamp: float
    position: np.ndarray            # (12,) URDF rad, JOINT_NAMES order (the link's filtered readings)
    velocity: np.ndarray            # (12,) rad/s
    imu_ok: bool                    # gyro/accel/orientation below have been set from a valid frame
    imu_stamp: float                # receipt time of the newest valid IMU frame
    gyro: np.ndarray                # (3,) rad/s, body frame, bias removed
    accel: np.ndarray               # (3,) m/s^2, body frame, +g up at rest
    orientation: tuple              # (w, x, y, z): roll/pitch from the gravity filter, yaw gyro-integrated
    flags: int
    armed: bool                     # the firmware's ST_ARMED
    getup_echo: bool                # the firmware's ST_GETUP


class _DriverRunner(rn.Runner):
    """The runner, its ``send`` gated by the driver: nothing after an e-stop, nothing ever in publish-only mode."""

    def __init__(self, core: "DriverCore", *a, **k):
        super().__init__(*a, **k)
        self._core = core

    def send(self, dd) -> int:
        core = self._core
        with core._send_lock:
            if core.publish_only:
                raise RuntimeError("publish-only: no SET_ALL")
            if core._halted:
                raise rn.Disarm("e-stop")
            seq = super().send(dd)
            core.n_sent += 1
            return seq


# ---------------------------------------------------------------------------------------------------- the core
class DriverCore:
    def __init__(self, port: str = DEFAULT_PORT, baud: int = DEFAULT_BAUD, contract: Contract | None = None,
                 mount=None, link=None, out=print, *, keep_frames: int = 4000, getup: str = "auto", clear: bool = False,
                 traj_timeout_s: float = 0.5, first_traj_timeout_s: float = 10.0, state_fresh_s: float = 0.1,
                 state_lost_s: float = 0.5, getup_cap_s: float = 20.0, step_clamp_deg: float = 20.0,
                 ramp_s: float = 1.0, bias_s: float = 1.0):
        if getup not in ("auto", "off"):
            raise ValueError("getup: 'auto' (probe the firmware) or 'off'")
        self.port, self.baud = port, baud
        self.c = contract if contract is not None else Contract.load()
        self.mount = np.asarray(rn.load_mount()[1] if mount is None else mount, dtype=float)
        self.map = JointMap(self.c)
        self.out = out
        self.keep_frames = int(keep_frames)
        self.getup_mode, self.clear = getup, clear
        self.traj_timeout_s, self.first_traj_timeout_s = float(traj_timeout_s), float(first_traj_timeout_s)
        self.state_fresh_s, self.state_lost_s, self.getup_cap_s = float(state_fresh_s), float(state_lost_s), float(getup_cap_s)
        self.step_clamp_dd = 10.0 * float(step_clamp_deg)
        self.ramp_s, self.bias_s = float(ramp_s), float(bias_s)
        self.link = link
        self._own_link = link is None
        self.runner: _DriverRunner | None = None
        self.publish_only = True                     # until start(False): nothing may be sent
        self.warnings: list[str] = []
        self.stop_reason = ""
        self.getup_available: bool | None = None     # None: not probed
        self.getup_note = "not probed"
        self.getups = 0
        self.n_sent = 0
        self.streaming = False
        self._send_lock = threading.RLock()
        self._arm_lock = threading.Lock()
        self._halted = False
        self._stop_req = threading.Event()
        self._stop_why = "stop"
        self._control_thread: threading.Thread | None = None
        # targets and locomotion state (set from other threads)
        self._tlock = threading.Lock()
        self._target_q = self.map.joint_from_dd(self.c.stand_dd)
        self._traj_t: float | None = None
        self._armed_t = 0.0
        self._loco: tuple[str | None, float] = (None, 0.0)
        self._getup_on = False
        self._g_entry = self._g_echo = 0
        # the state thread
        self._scond = threading.Condition()
        self._state: DriverState | None = None
        self._run = False
        self._state_thread: threading.Thread | None = None
        self._bias = np.zeros(3)
        self._imu_ready = False
        self._ob = ObservationBuilder(self.c, self.mount)
        self._gf = GravityFilter()
        self._gf_tick: int | None = None
        self._yaw = 0.0
        self._imu = (False, 0.0, np.zeros(3), np.zeros(3), (1.0, 0.0, 0.0, 0.0))
        self.frames_processed = 0

    # ---- reporting --------------------------------------------------------------------------------------------------
    def _warn(self, msg: str) -> None:
        self.warnings.append(msg)
        self.out("WARNING: " + msg)

    def status(self) -> dict:
        r = self.runner
        rec = self.link.record if self.link is not None else None
        return {"publish_only": self.publish_only, "streaming": self.streaming, "getup_available": self.getup_available,
                "getup_note": self.getup_note, "getup_on": self._getup_on, "getups": self.getups,
                "stop_reason": self.stop_reason, "warnings": list(self.warnings), "sent": self.n_sent,
                "missing_ticks": self._ob.missing, "frames": self.frames_processed,
                "record_dropped": rec.dropped if isinstance(rec, RollingRecord) else 0,
                "record_lost": rec.lost if isinstance(rec, RollingRecord) else 0,
                "gyro_bias": self._bias.tolist(), "tilt_cf_deg": None if r is None else r.tilt_cf}

    # ---- open, start, close -------------------------------------------------------------------------------------------
    def open(self) -> None:
        if self.link is None:
            self.link = Link(self.port, self.baud)
        self.link.record = RollingRecord(self.keep_frames)
        self.link.sent = collections.deque(maxlen=self.keep_frames)   # set_all appends while recording
        self.runner = _DriverRunner(self, self.link, self.c, self.mount, stdin=None, out=self.out)
        self._run = True
        self._state_thread = threading.Thread(target=self._state_loop, name="driver-state", daemon=True)
        self._state_thread.start()

    def start(self, publish_only: bool = True) -> None:
        """Open and read the link; ``publish_only`` False: arm and stream (``arm``)."""
        if self._state_thread is None:
            self.open()
        if publish_only:
            self.publish_only = True
            self._read_only_checks()
            self._measure_bias(refuse=False)
            return
        self.publish_only = False
        self.arm()

    def close(self) -> None:
        if self.streaming:
            self.stop(wait=True)
        self._run = False
        if self._state_thread is not None:
            self._state_thread.join(timeout=1.0)
        if self._own_link and self.link is not None:
            self.link.close()

    # ---- checks -----------------------------------------------------------------------------------------------------
    def _read_only_checks(self) -> None:
        """Publish-only: what the preflight would refuse, reported; nothing written."""
        link = self.link
        try:
            st = link.wait_state(1.0)
        except LinkError as exc:
            self._warn(f"no STATE: {exc}")
            return
        if not st.flags & p.ST_IMU_OK:
            self._warn("IMU absent (ST_IMU_OK clear): /imu/data is not published")
        latched = st.flags & (p.ST_FAULTS | p.ST_REJECTED | p.ST_RANGE)
        if latched:
            self._warn("STATE flags " + ", ".join(n for b, n in p.FLAG_NAMES.items() if latched & b)
                       + ": arming would be refused")
        try:
            offs, stored = read_offsets(link)
            diff = np.abs(offs - self.c.offsets_deg)
            if not all(stored) or np.any(diff > rn.OFFSET_REFUSE_DEG):
                self._warn(f"offsets {np.round(offs, 2).tolist()} (stored {list(map(bool, stored))}) differ from the "
                           f"contract's by up to {diff.max():.2f} deg: arming would be refused")
            elif np.any(diff > 1e-3):
                self._warn(f"offsets differ from the contract's by up to {diff.max():.3f} deg (under the 1 deg refusal)")
            bad = []
            for i in range(1, 13):
                for name, want in GAINS.items():
                    got = link.get_param(i, name)
                    if abs(got - want) > 1e-6 + 1e-3 * abs(want):
                        bad.append(f"{i}:{name}={got:g}")
                got = link.get_param(i, "pwm_scale")
                if not abs(got - PWM_SCALE) <= PWM_SCALE_TOL * PWM_SCALE:
                    bad.append(f"{i}:pwm_scale={got:g}")
            if bad:
                self.out("gains not yet the runner's (arming writes them): " + ", ".join(bad[:6])
                         + (" ..." if len(bad) > 6 else ""))
        except LinkError as exc:
            self._warn(f"read-only checks: {exc}")
        self.getup_note = "not probed (publish-only)"

    def _measure_bias(self, refuse: bool) -> None:
        try:
            self._bias = np.asarray(self.runner.measure_gyro_bias(self.bias_s), dtype=float)
        except SystemExit as exc:
            if refuse:
                raise Refused(str(exc)) from None
            self._warn(f"gyro bias not measured ({exc}); /imu/data uses no bias correction")
            self._bias = np.zeros(3)
        self._imu_ready = True

    def _wait_seq(self, seq: int, timeout: float):
        """The first STATE answering SET_ALL ``seq``, or None."""
        deadline = time.monotonic() + timeout
        st = None
        while time.monotonic() < deadline:
            try:
                st = self.link.wait_state(max(0.001, deadline - time.monotonic()), after=st)
            except LinkError:
                return None
            if st.seq == seq:
                return st
        return None

    def probe_getup(self) -> bool:
        """Does the firmware echo the get-up mode? One disarmed SET_ALL with SA_GETUP (enable 0, cap 0, SA_DISARM, never
        SA_ARM), then one without it. Done once per link."""
        if self.getup_available is not None:
            return self.getup_available
        if self.getup_mode == "off":
            self.getup_available, self.getup_note = False, "off by configuration"
            return False
        link = self.link
        pos = link.wait_state(1.0).pos_dd
        with self._send_lock:
            if self.publish_only or self._halted:
                raise Refused("no probe in publish-only mode or after an e-stop")
            seq = link.set_all(pos, enable=0, flags=p.SA_DISARM | p.SA_GETUP, cur_cap_ma=0)
        st = self._wait_seq(seq, 0.2)
        echo = st is not None and bool(st.flags & p.ST_GETUP)
        with self._send_lock:
            seq2 = link.set_all(pos, enable=0, flags=p.SA_DISARM, cur_cap_ma=0)
        st2 = self._wait_seq(seq2, 0.2)
        if echo and (st2 is None or st2.flags & p.ST_GETUP):
            raise Refused("the firmware's get-up mode did not clear after a frame without SA_GETUP")
        self.getup_available = echo
        if echo:
            self.getup_note = "firmware echoes the get-up mode"
        else:
            self.getup_note = ("no get-up echo (firmware without the get-up mode"
                               + ("" if st is not None else "; the probe frame got no STATE answering it") + ")")
            self._warn("get-up disabled: " + self.getup_note + "; a get-up request goes limp")
        return echo

    # ---- arming -----------------------------------------------------------------------------------------------------
    def arm(self) -> None:
        """Probe, preflight, gyro bias, ramp to the stand (its first frame arms), then stream in a thread."""
        if self.publish_only:
            raise Refused("publish-only: the driver never arms")
        with self._arm_lock:
            if self.streaming:
                return
            self._halted = False
            self._stop_req.clear()
            self.stop_reason = ""
            r = self.runner
            r.armed, r.mode, r.first_seq, r.last_dd, r.stop_reason = False, rn.MODE_WALK, None, None, ""
            try:
                self.probe_getup()
                r.warnings = []
                r.preflight(self.clear)
            except (SystemExit, LinkError) as exc:
                raise Refused(str(exc)) from None
            self.warnings += [w for w in r.warnings if w not in self.warnings]   # the offsets' warning
            self._measure_bias(refuse=True)
            r.start_imu()
            with self._tlock:
                self._target_q = self.map.joint_from_dd(self.c.stand_dd)
                self._traj_t = None
            self._getup_on = False
            gc.collect()
            gc.freeze()
            try:
                start = present(self.link)
                r.ramp(r.stand_dd, self.ramp_s, frm=start)
            except rn.StopRun as exc:
                self.stop_reason = f"stop in the stand ramp: {exc}"
                r.safe_end()
                gc.unfreeze()
                raise Refused(self.stop_reason) from None
            except (rn.Disarm, LinkError) as exc:
                self.stop_reason = f"disarm in the stand ramp: {exc}"
                self._limp()
                gc.unfreeze()
                raise Refused(self.stop_reason) from None
            except BaseException:
                self._limp()
                gc.unfreeze()
                raise
            self._armed_t = time.monotonic()
            self.streaming = True
            self._control_thread = threading.Thread(target=self._control, name="driver-control", daemon=True)
            self._control_thread.start()

    # ---- inputs -----------------------------------------------------------------------------------------------------
    def set_targets(self, names, positions=None) -> None:
        """Joint targets in URDF radians by name: ``set_targets({name: rad})`` or ``set_targets(names, positions)``.
        Unknown names are ignored; a missing joint keeps its last target."""
        items = names.items() if positions is None else zip(names, positions)
        idx = {n: i for i, n in enumerate(JOINT_NAMES)}
        with self._tlock:
            q = self._target_q.copy()
            for name, val in items:
                i = idx.get(name)
                if i is not None:
                    q[i] = float(val)
            self._target_q = q
            self._traj_t = time.monotonic()

    def targets(self) -> np.ndarray:
        with self._tlock:
            return self._target_q.copy()

    def set_locomotion_state(self, state: str, t: float | None = None) -> None:
        self._loco = (str(state), time.monotonic() if t is None else float(t))

    # ---- stops ------------------------------------------------------------------------------------------------------
    def _limp(self) -> None:
        with self._send_lock:
            try:
                self.link.disarm()
            finally:
                if self.runner is not None:
                    self.runner.armed = False

    def stop(self, why: str = "stop", wait: bool = True) -> str:
        """Graceful (ramp to the stand, hold, disarm); in a get-up, limp."""
        th = self._control_thread
        if th is not None and th.is_alive():
            self._stop_why = why
            self._stop_req.set()
            if wait:
                th.join(timeout=15.0)
        return self.stop_reason

    def estop(self) -> None:
        """Limp now: a DISARM frame, then IDLE; no frame is sent after it until ``arm``."""
        with self._send_lock:
            self._halted = True
            self._stop_req.set()
            self._stop_why = "e-stop"
            self._limp()

    # ---- the control thread -----------------------------------------------------------------------------------------
    def _getup_step(self, st, now: float) -> bool:
        s, t = self._loco
        fresh = s is not None and now - t <= self.state_fresh_s
        want = fresh and s in GETUP_STATES
        if self._getup_on and not fresh:
            if s is None or now - t > self.state_lost_s:
                raise rn.Disarm(f"locomotion/state lost for {self.state_lost_s:g} s in a get-up")
            want = True                                  # held through a short gap
        tick = int(st.tick)
        if want and not self._getup_on:
            if not self.getup_available:
                raise rn.Disarm(f"get-up requested (locomotion/state {s!r}) but the get-up is disabled: "
                                f"{self.getup_note}")
            self._getup_on = True
            self.getups += 1
            self._g_entry = self._g_echo = tick
            self.out(f"get-up {self.getups}: SA_GETUP on (locomotion/state {s!r})")
        elif self._getup_on and not want:
            self._getup_on = False
            self.out(f"get-up {self.getups}: ended (locomotion/state {s!r})")
        if self._getup_on:
            if st.flags & p.ST_GETUP:
                self._g_echo = tick
            if ((tick - self._g_echo) & 0xFFFFFFFF) * 0.005 > rn.ECHO_TIMEOUT_S:
                self.getup_available = False
                self.getup_note = "the firmware stopped echoing the get-up mode"
                self._warn("get-up disabled: " + self.getup_note)
                raise rn.Disarm("get-up: the firmware did not echo the get-up mode within "
                                f"{rn.ECHO_TIMEOUT_S:g} s")
            if ((tick - self._g_entry) & 0xFFFFFFFF) * 0.005 > self.getup_cap_s:
                raise rn.Disarm(f"get-up: longer than {self.getup_cap_s:g} s")
        return self._getup_on

    def _next_dd(self) -> np.ndarray:
        dd = self.map.dd_from_joint(self.targets())
        last = self.runner.last_dd
        if last is not None:
            last = np.asarray(last, dtype=float)
            dd = np.clip(dd, last - self.step_clamp_dd, last + self.step_clamp_dd)
        why = target_refusal(_NO_BOUNDS, {"dd": dd})
        if why:
            raise rn.Disarm(f"target check: {why}")
        return dd

    def _control(self) -> None:
        link, r = self.link, self.runner
        st = link.latest
        reason = ""
        try:
            while True:
                if self._stop_req.is_set():
                    raise rn.StopRun(self._stop_why)
                try:
                    st = link.wait_state(0.025, after=st)
                except LinkError as exc:
                    raise rn.StopRun(f"STATE gap: {exc}") from exc
                now = time.monotonic()
                getup = self._getup_step(st, now)
                t_traj = self._traj_t
                if t_traj is None:
                    if now - self._armed_t > self.first_traj_timeout_s:
                        raise rn.StopRun(f"no trajectory within {self.first_traj_timeout_s:g} s of arming")
                elif now - t_traj > self.traj_timeout_s:
                    raise rn.StopRun(f"no trajectory for {self.traj_timeout_s:g} s")
                dd = self._next_dd()
                with self._send_lock:
                    r.mode = rn.MODE_GETUP if getup else rn.MODE_WALK
                    r.send(dd)
                r.watch()
        except rn.StopRun as exc:
            if self._halted:
                reason = "e-stop"
            elif self._getup_on:
                reason = f"stop: {exc} (in a get-up: limp)"
                self._limp()
            else:
                reason = f"stop: {exc}"
                r.mode = rn.MODE_WALK
                r.safe_end()
                reason += r.stop_reason if r.stop_reason.startswith(";") else ""
        except rn.Disarm as exc:
            if self._halted:
                reason = "e-stop"                        # estop() has sent DISARM and IDLE already
            else:
                reason = f"disarm: {exc}"
                self._limp()
        except BaseException as exc:   # noqa: BLE001 - any failure: limp
            reason = f"disarm: {type(exc).__name__}: {exc}"
            self._limp()
        finally:
            r.mode = rn.MODE_WALK
            self._getup_on = False
            self.streaming = False
            self.stop_reason = reason
            gc.unfreeze()
            self.out(f"driver stopped: {reason}")

    # ---- the state thread -------------------------------------------------------------------------------------------
    def _process(self, s) -> None:
        self._ob.push(s)
        self.frames_processed += 1
        if not self._imu_ready or not imu_valid(s, p.ST_IMU_OK):
            return
        tick = int(s.tick)
        if self._gf_tick is not None:
            gap = (tick - self._gf_tick) & 0xFFFFFFFF
            if gap == 0 or gap >= 0x80000000:
                return
            dt = min(gap, 20) * 0.005
        else:
            dt = 0.005
        self._gf_tick = tick
        gyro = self.mount @ (np.asarray(s.gyr_ddps, dtype=float) * 0.1 * DEG - self._bias)
        acc_mg = self.mount @ np.asarray(s.acc_mg, dtype=float)
        self._gf.update(gyro, acc_mg, dt)
        g = self._gf.g
        if g is not None:
            self._yaw += float(np.dot(gyro, -g)) * dt
            quat = quaternion_from_gravity(g, self._yaw)
            self._imu = (True, s.t_rx, gyro, acc_mg * (G_MPS2 / 1000.0), quat)

    def _state_loop(self) -> None:
        link = self.link
        rec = link.record
        idx = len(rec)
        st = None
        while self._run:
            try:
                st = link.wait_state(0.1, after=st)
            except LinkError:
                if link.error is not None:
                    self._warn(f"link reader stopped: {link.error!r}")
                    return
                continue
            new, idx = rec.since(idx)
            if not new:
                continue
            for s in new:
                self._process(s)
            s = new[-1]
            imu_ok, imu_t, gyro, acc, quat = self._imu
            ds = DriverState(tick=int(s.tick), seq=int(s.seq), stamp=s.t_rx,
                             position=self.map.joint_from_dd(position(s)),
                             velocity=self.map.to_joint(self._ob.vf.velocity()),
                             imu_ok=imu_ok, imu_stamp=imu_t, gyro=gyro, accel=acc, orientation=quat,
                             flags=int(s.flags), armed=bool(s.flags & p.ST_ARMED), getup_echo=bool(s.flags & p.ST_GETUP))
            with self._scond:
                self._state = ds
                self._scond.notify_all()

    def state(self) -> DriverState | None:
        """The newest converted frame (None before the first)."""
        return self._state

    def wait_state(self, after_tick: int | None = None, timeout: float = 0.1) -> DriverState | None:
        """The newest converted frame newer than ``after_tick``, or None after ``timeout``."""
        deadline = time.monotonic() + timeout
        with self._scond:
            while self._state is None or (after_tick is not None and self._state.tick == after_tick):
                left = deadline - time.monotonic()
                if left <= 0:
                    return None
                self._scond.wait(left)
            return self._state
