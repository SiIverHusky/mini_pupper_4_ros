# SPDX-License-Identifier: Apache-2.0
"""The core of a ROS 2 driver for the Mini Pupper 4 SKU2 (Raspberry Pi 5 + ESP32 servo board), without ROS.

It makes the robot look like the MuJoCo bridge (``mini_pupper_4_mujoco/bridge_node.py``): joint angles in URDF radians
(``JOINT_NAMES``, the bridge's ``sim.JOINT_NAMES`` order), the IMU in the body frame, and joint targets by name. It
wraps the robot runner of ``mini_pupper_4_rl`` (``mp4_rl.deploy``): the link, the preflight, the gyro bias, arming,
the stand ramp, the safe end and the firmware-state watch are the runner's own code, imported, not copied.

Two firmware styles (``firmware_style``, found when the link is opened and logged)
  ``streaming``: the board sends STATE at 200 Hz from power-on, with no frame from the host (the runner's own firmware).
  ``session``: the board is silent until the host sends a frame. Any valid frame opens a session: the board takes the
      robot from its own gait and only then sends STATE and answers requests that need the servo boards. Before the
      session's first ARM the servos hold their pose; DISARM, IDLE, ARM, the watchdog or a guard trip ends that hold,
      after which disarmed means limp. Two seconds without a frame end the session: the servos go limp, then the board
      glides the legs into its own stand (the robot stands itself up). There is no get-up mode.
  Nothing is sent while finding out: STATE within ``detect_s`` (0.5 s) of opening is the streaming style. On the session
  style the driver opens the session with a disarmed frame (enable 0, flags 0, cap 0: never SA_DISARM, so a standing
  robot keeps standing), waits for STATE, then ``warm_s`` (1 s) before its first request, as a late answer to a request
  sent while the board takes the robot would be taken for the next request's. From then on the KEEPALIVE, the same
  disarmed frame at ``keepalive_hz`` (50 Hz), runs whenever the driver is not armed, so the session never ends while
  the driver runs; ``release()`` stops it. A streaming-style board whose STATE stops for 1 s while not armed is taken
  for a session-style board (an earlier session that has ended) and the keepalive starts.

Modes
  ``start(publish_only=True)``: the link is opened and read; nothing is sent but read requests (offsets, gains) and,
      on the session style, the keepalive. No arming, no gain writes, no get-up probe.
  ``arm_request()``: arms a driver started publish-only (the sensors and the rest of the stack first, the legs last).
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
gap (``state_gap_s``, 80 ms: on the robot the longest interval of a good run was 49.5 ms, and the board's own
watchdog acts at 100 ms), an invalid IMU frame, a non-finite target: graceful (``Runner.safe_end``: ramp to the stand, hold, disarm),
except in a get-up: limp. The firmware not armed, a failed target check, the get-up rules, an exception: limp at once.
``estop()``: limp now (DISARM frame, then IDLE). On the streaming style no frame follows it until ``arm``; on the
session style the keepalive goes on, so the robot stays limp (the session does not end and the board does not stand the
robot up) until ``release()``.

The get-up (``set_locomotion_state``, the walker's ``locomotion/state``). The get-up flag is on while the latest state is
``getting_up`` or ``fallen`` (the walker reports ``fallen`` in the get-up's lying phase and after it gives up) and at
most ``state_fresh_s`` old; it is held through a gap in the state messages up to ``state_lost_s``, after which the
driver goes limp. While on, every SET_ALL carries SA_GETUP (``Runner.mode = MODE_GETUP``); the firmware must echo
ST_GETUP (the runner's 0.2 s rule, else limp and the get-up is disabled); ``getup_cap_s`` (20 s) in one get-up: limp.
A walker that gives up publishes ``fallen`` and no more trajectories: the trajectory timeout in a get-up is limp.
The probe (streaming style only): before arming, one disarmed frame (enable 0, cap 0, SA_DISARM | SA_GETUP, never
SA_ARM) and one without the bit. No ST_GETUP in reply (a firmware without the get-up mode): the get-up is disabled and
reported, no further frame carries SA_GETUP, and a get-up request goes limp at once (the walking guard would trip with a
lying robot). The session style has no get-up mode: no probe (its DISARM would drop a standing robot), the get-up is
disabled and reported.

The contract (``resolve_contract``): a contract file, or the walker policy folder's ``sku2_contract.json``; both given
and different (sha256): refused. Its sha256 is reported.

``link.record`` is a ``RollingRecord``: absolute indices (``len`` counts every frame ever recorded, ``rec[i:]`` takes
absolute ``i``) as the runner's ``_rec_i`` and ``feed_imu`` need, while only the last ``keep_frames`` are held.
"""
from __future__ import annotations

import collections
import gc
import hashlib
import math
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from mp4_rl.common.policy import CONTRACT_JSON, DD0, Contract, contract_tendon_coefs
from mp4_rl.deploy.mp4link import protocol as p
from mp4_rl.deploy.mp4link.cli import GAINS, PWM_SCALE, PWM_SCALE_TOL, read_offsets
from mp4_rl.deploy.mp4link.link import DEFAULT_BAUD, DEFAULT_PORT, Link, LinkError
from mp4_rl.deploy.runner import runner as rn
from mp4_rl.deploy.runner.checks import target_refusal
from mp4_rl.deploy.runner.estimators import DEG, GravityFilter, ObservationBuilder, imu_valid
from mp4_rl.deploy.runner.feedback import position

PRESENT_FRAMES = 5
PRESENT_TRIES = 3
PRESENT_WARN_DD = 50.0       # a spread above 5 deg over the frames is reported (never refused)
present_note = print         # where a wide spread is reported (DriverCore sets it to its own warning)

# The servos' control mode and gains written at arming. "pwm": the gains the policies were identified with (the
# runner's own). "current": the servo boards' current loop, with the board firmware's "Normal (walk / demo)" gain
# preset (main/robot/moves_mpe.inc); reported to work with the learned walker on the robot, not measured in simulation.
SERVO_MODES = {
    "pwm": {**GAINS, "kp_current": 0.0},
    "current": {"control_mode": 0.0, "kp_position": 80.0, "kd_position": 800.0, "kff_current": 0.00035,
                "max_pwm_duty_cycle": 0.99, "kp_current": 0.0006},
}


def use_servo_mode(mode: str) -> dict:
    """Make ``mode`` the gains every check and the runner's preflight write and read back (in place: the runner holds
    the same dict); returns the mode's full set."""
    want = SERVO_MODES[mode]
    for k in GAINS:
        GAINS[k] = want[k]
    return want


def _present_once(link: Link) -> tuple[np.ndarray, float]:
    """(the median position over ``PRESENT_FRAMES`` STATE frames with fresh feedback, the widest spread of one servo)."""
    states = []
    for _ in range(10 * PRESENT_FRAMES):
        st = link.wait_state(1.0)
        if st.boards == 0x0F:
            states.append(st)
            if len(states) == PRESENT_FRAMES:
                break
    if len(states) < PRESENT_FRAMES:
        raise LinkError("no fresh feedback from every board")
    pos = np.array([position(st) for st in states], dtype=float)
    med = np.median(pos, axis=0)
    spread = pos.max(axis=0) - pos.min(axis=0)
    if np.any(med < 100) or np.any(med > 3000):      # outside what a mounted servo can read: not a position
        raise LinkError("implausible positions (dd): median %s" % med.astype(int).tolist())
    return med, float(spread.max())


def present(link: Link) -> np.ndarray:
    """The joint positions before arming: the median of a few frames.

    On a standing robot one servo's reading can jump a few degrees between two frames now and then (a noisy position
    reading, not motion: 2.5-2.9 deg within 5 ms on one servo of one unit, which the runner's 2 deg agreement between
    two frames refused). The median ignores such a frame. A spread above 5 deg is reported and never refused; the stand
    ramp starts from the median. Only a median outside a servo's range is refused (after ``PRESENT_TRIES`` tries).
    """
    for i in range(PRESENT_TRIES):
        try:
            med, spread = _present_once(link)
            if spread > PRESENT_WARN_DD:
                present_note(f"joint readings spread {spread / 10:.1f} deg over {PRESENT_FRAMES} frames before arming "
                             "(the median is used)")
            return med
        except LinkError as exc:
            if "implausible positions" not in str(exc) or i == PRESENT_TRIES - 1:
                raise
            time.sleep(0.05)


rn.present = present      # the runner's own arming checks read the joints through the same call

# The bridge's order (sim.JOINT_NAMES): FR, FL, RR, RL x hip, upper, lower = the servo order.
_URDF_LEG = {"FR": "front_right", "FL": "front_left", "RR": "back_right", "RL": "back_left"}
JOINT_NAMES = [f"{_URDF_LEG[g]}_{j}" for g in ("FR", "FL", "RR", "RL")
               for j in ("hip_joint", "leg_upper_joint", "leg_lower_joint")]
G_MPS2 = 9.80665
GETUP_STATES = ("getting_up", "fallen")
STREAMING, SESSION = "streaming", "session"
RELEASE_S = 2.0                                    # a session-style board ends the session this long after the last frame
WALKER_CONTRACT = "sku2_contract.json"
_NO_BOUNDS = SimpleNamespace(bounds=None)          # target_refusal's track-end check alone (no policy bounds here)


class Refused(RuntimeError):
    """Arming refused or failed before streaming (nothing is armed afterwards)."""


def sha256_file(path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def resolve_contract(contract: str = "", walker_policy_dir: str = "") -> tuple[Path, str]:
    """(the contract file to use, its sha256). ``contract`` if given, else ``<walker_policy_dir>/sku2_contract.json`` if
    given, else the packaged SKU2 contract. Both given: their sha256 must agree (the walker and the driver on one
    calibration), else ``Refused``."""
    walker = Path(walker_policy_dir) / WALKER_CONTRACT if walker_policy_dir else None
    if walker is not None and not walker.is_file():
        raise Refused(f"walker_policy_dir: no {walker}")
    path = Path(contract) if contract else walker if walker is not None else Path(CONTRACT_JSON)
    if not path.is_file():
        raise Refused(f"contract: no {path}")
    sha = sha256_file(path)
    if walker is not None and contract:
        other = sha256_file(walker)
        if other != sha:
            raise Refused(f"the contract {path} (sha256 {sha[:12]}) is not the walker's {walker} (sha256 {other[:12]}): "
                          "give one of them, or the same file")
    return path, sha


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
    """The runner, its ``send`` gated by the driver: nothing after an e-stop, nothing ever in publish-only mode (the
    keepalive is not sent through it)."""

    def __init__(self, core: "DriverCore", *a, **k):
        super().__init__(*a, **k)
        self._core = core

    def preflight(self, clear: bool = False) -> None:
        """The runner's preflight, with this mode's current-loop gain in place of the runner's fixed 0, read back."""
        link, kpc = self.link, SERVO_MODES[self._core.servo_mode]["kp_current"]
        orig = link.set_param
        link.set_param = lambda i, name, value: orig(i, name, kpc if name == "kp_current" else value)
        try:
            super().preflight(clear)
        finally:
            del link.set_param
        for i in range(1, 13):
            got = link.get_param(i, "kp_current")
            if abs(got - kpc) > 1e-9 + 1e-3 * abs(kpc):
                raise SystemExit(f"servo {i} kp_current = {got:g}, not {kpc:g} after writing it")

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
                 ramp_s: float = 1.0, bias_s: float = 1.0, detect_s: float = 0.5, warm_s: float = 1.0,
                 keepalive_hz: float = 50.0, bias_wait_s: float = 10.0, temp_limp_c: float = 80.0,
                 fault_clear_below_c: float = 55.0, state_gap_s: float = 0.08, servo_mode: str = "pwm"):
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
        self.detect_s, self.warm_s = float(detect_s), float(warm_s)
        self.bias_wait_s = float(bias_wait_s)
        self.state_gap_s = float(state_gap_s)        # no STATE for this long while streaming: graceful stop
        self.temp_limp_dc = 10.0 * float(temp_limp_c)             # 0 or less: no backstop
        self.fault_clear_below_dc = 10.0 * float(fault_clear_below_c)
        self.temp_max_dc, self.temp_max_servo, self.cur_max_ma = 0.0, 0, 0.0     # since the link was opened
        self.temp_now_dc = 0.0                       # the hottest servo in the newest frame
        self._hot_since: float | None = None
        self.keepalive_period = 1.0 / max(20.0, float(keepalive_hz))
        self.firmware_style: str | None = None       # STREAMING or SESSION, once the link is open
        self.n_keepalive = 0
        self._keepalive = False                      # send the disarmed keepalive while not armed (session style)
        self._released = False
        self._session_t = 0.0                        # when the session was opened (session style)
        self._ka_run = False
        self._ka_thread: threading.Thread | None = None
        self.link = link
        self._own_link = link is None
        self.runner: _DriverRunner | None = None
        self.publish_only = True                     # until start(False): nothing may be sent
        self.warnings: list[str] = []
        self.link_error: str | None = None     # set when the board gave no STATE at bring-up
        self.servo_mode = servo_mode
        use_servo_mode(servo_mode)
        self.stop_reason = ""
        self.getup_available: bool | None = None     # None: not probed
        self.getup_note = "not probed"
        self.getups = 0
        self.n_sent = 0
        self.streaming = False
        self._send_lock = threading.RLock()
        self._arm_lock = threading.Lock()
        self._halted = False
        self._estopped = False            # latched for the driver's life: an e-stop is never undone by arming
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
        global present_note
        present_note = self._warn
        self.frames_processed = 0
        self.state_gap_max = 0.0          # the longest wait between two STATE frames in the control loop (s)

    # ---- reporting --------------------------------------------------------------------------------------------------
    def _warn(self, msg: str) -> None:
        self.warnings.append(msg)
        self.out("WARNING: " + msg)

    def status(self) -> dict:
        r = self.runner
        rec = self.link.record if self.link is not None else None
        return {"publish_only": self.publish_only, "servo_mode": self.servo_mode, "streaming": self.streaming, "firmware_style": self.firmware_style,
                "keepalive": self._keepalive, "released": self._released, "keepalive_sent": self.n_keepalive,
                "getup_available": self.getup_available,
                "getup_note": self.getup_note, "getup_on": self._getup_on, "getups": self.getups,
                "stop_reason": self.stop_reason, "warnings": list(self.warnings), "sent": self.n_sent,
                "missing_ticks": self._ob.missing, "frames": self.frames_processed,
                "state_gap_max_ms": round(self.state_gap_max * 1e3, 1),
                "crc_errors": self.link.parser.crc_errors if self.link is not None else 0,
                "tick_gaps": self.link.tick_gaps if self.link is not None else 0,
                "record_dropped": rec.dropped if isinstance(rec, RollingRecord) else 0,
                "record_lost": rec.lost if isinstance(rec, RollingRecord) else 0,
                "gyro_bias": self._bias.tolist(), "tilt_cf_deg": None if r is None else r.tilt_cf,
                "temp_max_c": round(self.temp_max_dc / 10, 1), "temp_max_servo": self.temp_max_servo,
                "temp_now_c": round(self.temp_now_dc / 10, 1), "cur_max_ma": int(self.cur_max_ma)}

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
        self._ka_run = True
        self._ka_thread = threading.Thread(target=self._keepalive_loop, name="driver-keepalive", daemon=True)
        self._ka_thread.start()

    def start(self, publish_only: bool = True) -> None:
        """Open and read the link (and, on the session style, open the session); ``publish_only`` False: arm and stream
        (``arm``)."""
        if self._state_thread is None:
            self.open()
        try:
            self.open_session()
        except LinkError as exc:
            if not publish_only:
                raise Refused(str(exc)) from None
            self.link_error = str(exc)
            self._warn(str(exc))
            return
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
        if self._keepalive and self.firmware_style == SESSION:
            self._warn(f"no more frames: the board ends the session in about {RELEASE_S:g} s and stands the robot up "
                       "by itself (the legs move)")
        self._keepalive = False
        self._ka_run = False
        if self._ka_thread is not None:
            self._ka_thread.join(timeout=1.0)
        self._run = False
        if self._state_thread is not None:
            self._state_thread.join(timeout=1.0)
        if self._own_link and self.link is not None:
            self.link.close()

    # ---- the firmware style, the session, the keepalive ---------------------------------------------------------------
    def open_session(self) -> None:
        """Find the firmware style (once: nothing sent while finding out), and on the session style open the session
        (or reopen it after ``release``): the keepalive on, STATE, then ``warm_s`` before any request. Raises
        ``LinkError`` when no STATE comes."""
        link = self.link
        if self.firmware_style is None:
            try:
                link.wait_state(self.detect_s)
                self.firmware_style = STREAMING
                self.out("firmware style: streaming (STATE before any frame from the driver)")
            except LinkError:
                link.check()
                self.firmware_style = SESSION
                self.out("firmware style: session (no STATE before a frame): opening the session with a disarmed frame "
                         f"(enable 0, flags 0); the keepalive keeps it open; get-up unavailable")
        if self.firmware_style != SESSION or (self._keepalive and time.monotonic() - self._session_t > self.warm_s):
            return
        self._start_keepalive()
        link.wait_state(3.0)
        left = self._session_t + self.warm_s - time.monotonic()
        if left > 0:
            time.sleep(left)                     # the board answers requests once it has taken the robot

    def _start_keepalive(self) -> None:
        if not self._keepalive:
            self._session_t = time.monotonic()
            self._released = False
            self._keepalive = True
            self._send_keepalive()

    def _send_keepalive(self) -> None:
        link = self.link
        with self._send_lock:
            if not self._keepalive or (self.runner is not None and self.runner.armed):
                return
            st = link.latest
            link.set_all(st.pos_dd if st is not None else [1550] * 12, enable=0, flags=0, cur_cap_ma=0)
            self.n_keepalive += 1

    def _keepalive_loop(self) -> None:
        nxt = time.monotonic()
        while self._ka_run:
            try:
                if self._keepalive:
                    self._send_keepalive()
                elif self.firmware_style == STREAMING and not self._released and not self.streaming:
                    st = self.link.latest
                    if st is not None and time.monotonic() - st.t_rx > 1.0 and not (self.runner and self.runner.armed):
                        self.firmware_style = SESSION
                        self.getup_available, self.getup_note = False, "session-style firmware: no get-up mode"
                        self._warn("STATE stopped for 1 s: a session-style firmware (an earlier session ended); "
                                   "the keepalive opens a new one")
                        self._start_keepalive()
            except Exception as exc:     # noqa: BLE001 - a closed port: the reader reports it
                if self._ka_run:
                    self.out(f"keepalive: {type(exc).__name__}: {exc}")
            nxt += self.keepalive_period
            delay = nxt - time.monotonic()
            if delay < -self.keepalive_period:
                nxt = time.monotonic()
            elif delay > 0:
                time.sleep(delay)

    def release(self) -> str:
        """Session style: stop the keepalive, so the board ends the session and stands the robot up by itself. Refused
        while streaming."""
        if self.streaming:
            return "streaming: stop or e-stop first"
        if self.firmware_style != SESSION or not self._keepalive:
            return "nothing to release"
        self._keepalive = False
        self._released = True
        msg = (f"released: no more frames; the board stands the robot up by itself in about {RELEASE_S:g} s "
               "(the legs move)")
        self._warn(msg)
        return msg

    # ---- checks -----------------------------------------------------------------------------------------------------
    def _read_only_checks(self) -> None:
        """Publish-only: what the preflight would refuse, reported; nothing written."""
        link = self.link
        try:
            st = link.wait_state(1.0)
        except LinkError as exc:
            self.link_error = str(exc)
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
        """The gyro's mean over ``bias_s`` of a still robot. When arming (``refuse``) a moving robot is waited for, up
        to ``bias_wait_s``, then refused."""
        deadline = time.monotonic() + (self.bias_wait_s if refuse else 0.0)
        while True:
            try:
                self._bias = np.asarray(self.runner.measure_gyro_bias(self.bias_s), dtype=float)
                break
            except SystemExit as exc:
                if refuse and time.monotonic() < deadline and not self._estopped:
                    self.out("waiting for the robot to be still (gyro bias)")
                    continue
                if refuse:
                    raise Refused(str(exc)) from None
                self._warn(f"gyro bias not measured ({exc}); /imu/data uses no bias correction")
                self._bias = np.zeros(3)
                break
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
        if self.firmware_style == SESSION:
            self.getup_available, self.getup_note = False, "session-style firmware: no get-up mode (no probe)"
            self._warn("get-up disabled: " + self.getup_note + "; a get-up request goes limp")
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
    def arm_request(self) -> None:
        """Arm a driver that was started publish-only (sensors first, legs last). A refusal leaves it publish-only."""
        if self.streaming:
            return
        self.publish_only = False
        try:
            self.arm()
        except BaseException:
            self.publish_only = True
            raise

    def _clear_for(self, st) -> bool:
        """Clear the board's latched fault when arming? Always with ``clear``. Otherwise a current or temperature fault
        (the board's guards, tripped in an earlier run) is cleared once every servo is below ``fault_clear_below_c``;
        a hot robot and a board fault are refused."""
        latched = st.flags & (p.ST_FAULTS | p.ST_REJECTED)
        if self.clear or not latched:
            return self.clear
        names = ", ".join(n for b, n in p.FLAG_NAMES.items() if latched & b)
        if latched & p.ST_FAULT_BOARD:
            raise Refused(f"fault latched: {names} (servo {st.fault_servo}): look at the board; clear:=true to arm anyway")
        hot = float(np.max(st.temp_dc))
        if latched & p.ST_FAULTS and hot >= self.fault_clear_below_dc:
            raise Refused(f"fault latched: {names} (servo {st.fault_servo}) and the hottest servo is at {hot / 10:.1f} degC: "
                          f"let the robot rest limp or switched off until it is below {self.fault_clear_below_dc / 10:g} degC")
        self.out(f"clearing the latched {names} (hottest servo {hot / 10:.1f} degC)")
        return True

    def arm(self) -> None:
        """Probe, preflight, gyro bias, ramp to the stand (its first frame arms), then stream in a thread."""
        if self.publish_only:
            raise Refused("publish-only: the driver never arms")
        with self._arm_lock:
            if self.streaming:
                return
            if self._estopped:
                raise Refused("e-stopped: this driver stays limp; restart it to arm again")
            self._halted = False
            self._stop_req.clear()
            self.stop_reason = ""
            r = self.runner
            r.armed, r.mode, r.first_seq, r.last_dd, r.stop_reason = False, rn.MODE_WALK, None, None, ""
            try:
                self.open_session()
                self.probe_getup()
                r.warnings = []
                r.preflight(self._clear_for(self.link.wait_state(1.0)))
            except (SystemExit, LinkError) as exc:
                raise Refused(str(exc)) from None
            self.warnings += [w for w in r.warnings if w not in self.warnings]   # the offsets' warning
            self._measure_bias(refuse=True)
            if self._estopped:                                   # an e-stop during the session's start or the checks
                raise Refused("e-stopped while preparing to arm: this driver stays limp")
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
        """Limp now: a DISARM frame at once, then (under the send lock) DISARM and IDLE. No target frame follows it until
        ``arm``. On the session style the keepalive goes on: the robot stays limp until ``release``."""
        self._estopped = True
        self._halted = True
        self._stop_req.set()
        self._stop_why = "e-stop"
        link = self.link
        st = link.latest
        link.set_all(st.pos_dd if st is not None else [1550] * 12, enable=0, flags=p.SA_DISARM, cur_cap_ma=0)
        with self._send_lock:
            self._limp()
        if self.firmware_style == SESSION and self._keepalive:
            self.out("e-stop: limp; the keepalive holds the session open so the board does not stand the robot up "
                     "(release: ~/release)")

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
        self.state_gap_max = 0.0
        t_prev = time.monotonic()
        try:
            while True:
                if self._stop_req.is_set():
                    raise rn.StopRun(self._stop_why)
                try:
                    st = link.wait_state(self.state_gap_s, after=st)
                except LinkError as exc:
                    self.state_gap_max = max(self.state_gap_max, time.monotonic() - t_prev)
                    raise rn.StopRun(f"STATE gap: {exc}") from exc
                now = time.monotonic()
                if now - t_prev > self.state_gap_max:
                    self.state_gap_max = now - t_prev
                t_prev = now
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
            self.out(f"driver stopped: {reason} (longest STATE interval while streaming "
                     f"{self.state_gap_max * 1e3:.1f} ms; hottest servo {self.temp_max_dc / 10:.1f} degC (servo "
                     f"{self.temp_max_servo}), largest current {self.cur_max_ma:.0f} mA since the link opened)")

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
            self._watch_servos(s)
            imu_ok, imu_t, gyro, acc, quat = self._imu
            ds = DriverState(tick=int(s.tick), seq=int(s.seq), stamp=s.t_rx,
                             position=self.map.joint_from_dd(position(s)),
                             velocity=self.map.to_joint(self._ob.vf.velocity()),
                             imu_ok=imu_ok, imu_stamp=imu_t, gyro=gyro, accel=acc, orientation=quat,
                             flags=int(s.flags), armed=bool(s.flags & p.ST_ARMED), getup_echo=bool(s.flags & p.ST_GETUP))
            with self._scond:
                self._state = ds
                self._scond.notify_all()

    def _watch_servos(self, s) -> None:
        """The hottest servo and the largest current, recorded; any servo above ``temp_limp_c`` for 1 s: limp (the
        board's own guard counts armed servos only, and a robot holding its stand heats too)."""
        t = np.asarray(s.temp_dc, dtype=float)
        t = np.where(t > 1500, 0.0, t)                    # the board ignores such readings too
        i = int(np.argmax(t))
        self.temp_now_dc = float(t[i])
        if t[i] > self.temp_max_dc:
            self.temp_max_dc, self.temp_max_servo = float(t[i]), i + 1
        self.cur_max_ma = max(self.cur_max_ma, float(np.max(np.abs(s.cur_ma))))
        if self.temp_limp_dc <= 0 or t[i] < self.temp_limp_dc or self._estopped:
            self._hot_since = None
            return
        if self._hot_since is None:
            self._hot_since = s.t_rx
        elif s.t_rx - self._hot_since >= 1.0:
            self._warn(f"servo {i + 1} at {t[i] / 10:.1f} degC (limit {self.temp_limp_dc / 10:g}): limp")
            try:
                self.estop()
            except Exception as exc:     # noqa: BLE001
                self.out(f"limp failed: {type(exc).__name__}: {exc}")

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
