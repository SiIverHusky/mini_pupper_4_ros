# SPDX-License-Identifier: Apache-2.0
"""A fake servo board with the session rules of the robot firmware's RL link (MangDang ``minipupper_4_mcu``, branch firmware-dev,
``main/pi/rl_link.cc``), on a pty. It subclasses the runner's ``FakeRobot`` (tests/cpu/fake_esp32.py: the calibration,
the IMU mounting, the IMU script, the parameters, the offsets) and replaces its link rules:

- Silent until a valid frame. A valid frame (a SET_ALL or a request; outside a session a SET_ALL with flags beyond
  ARM|DISARM|CLEAR or an enable beyond 12 bits, or a request with cmd > 14 or servo > 12, is dropped) opens a session.
  Taking the robot lasts ``take_s``; STATE (200 Hz) is sent only inside a session, from the end of the take.
- The session ends ``release_s`` after the last frame: the servos go IDLE ("limp"), the board takes the robot back and
  glides the legs into its stand ("re-stand"), the gains written during the session are restored.
- Before the first ARM of a session the servos HOLD their pose. ARM, DISARM, an IDLE request, the watchdog or a guard
  trip ends the hold; from then on disarmed means every servo IDLE.
- Requests and SET_ALL frames are handled in order by one task, as on the board: a request that needs the servo boards
  (PING, IDLE, gains, live values, status) and an ARM wait (up to ``wait_s``, 1.5 s) until the robot is taken; frames
  behind it wait too. A response carries the command and the servo, not the parameter id, so a late answer is taken by
  the host for the next request to the same servo with the same command.
- No get-up mode: the SA_GETUP bit is ignored and never echoed. No ST_RANGE, no ST_HOT.
- Guards on armed, enabled servos: current above 500 mA for 0.5 s, housing temperature above 60.0 degC for 1 s
  (both latched; the ARM is refused while one is latched). The watchdog: armed and no SET_ALL for 100 ms.

``events``: (name, time.monotonic()) for "session-start", "taken", "hold-end", "limp", "re-stand", "session-end".
"""
from __future__ import annotations

import os
import queue
import select
import struct
import threading
import time

from fake_esp32 import FakeRobot

from mp4_rl.deploy.mp4link import protocol as p

N_PARAMS = 15                                     # the boards' parameter table (pwm_scale and two calibration words)
OFFSET_MAX_DEG = 45.0
_NEEDS_BOARDS = (p.CMD_SET_KP, p.CMD_SET_KD, p.CMD_GET_PARAM, p.CMD_SET_PARAM, p.CMD_GET_LIVE, p.CMD_GET_STATUS)


class FakeSessionRobot(FakeRobot):
    def __init__(self, contract, mount, gains, *, take_s: float = 0.2, release_s: float = 2.0, wait_s: float = 1.5,
                 guard_cur=(500, 0.5), guard_temp=(600, 1.0), watchdog_s: float = 0.1, tick_s: float = 0.005):
        self.take_s, self.release_s, self.wait_s = float(take_s), float(release_s), float(wait_s)
        self.guard_temp = guard_temp
        self.events: list[tuple[str, float]] = []
        self.session = False
        self.want = False
        self.ready = False
        self.hold = True
        self.last_frame = 0.0
        self.sessions = 0
        self.dropped = 0                              # frames dropped outside a session
        self.lost = 0                                 # frames to the host not written: the host was not reading
        self.requests: list[tuple[float, int, int]] = []   # (time, cmd, servo) of every request taken
        self.over_temp_s = [0.0] * 12
        self._take_until = 0.0
        self._syncs = 0
        self._saved_params = None
        self._q: queue.Queue = queue.Queue()
        self._ready_ev = threading.Event()
        self._wlock = threading.Lock()
        super().__init__(contract, mount, gains, tick_s=tick_s, watchdog_s=watchdog_s)
        self.echo = False
        self.guard_cur = tuple(guard_cur)
        self.guard_getup_cur = tuple(guard_cur)       # no get-up mode: the walking limits always
        self.stand = list(self.pos)
        for s in range(1, 13):
            for pid in range(len(self.params[s]), N_PARAMS):
                self.params[s][pid] = 0.0
            self.params[s][p.RANGE_PARAM] = p.RANGE_DD / 10.0
        self._worker = threading.Thread(target=self._task, daemon=True)
        self._worker.start()

    # ---- what the tests read ---------------------------------------------------------------------------------------
    def names(self) -> list[str]:
        return [e[0] for e in self.events]

    def mode(self) -> str:
        with self.lock:
            return "armed" if self.armed else "hold" if self.hold else "limp"

    def _event(self, name: str) -> None:
        self.events.append((name, time.monotonic()))

    def _end_hold(self) -> None:          # caller holds self.lock
        if self.hold:
            self.hold = False
            self._event("hold-end")

    def _disarm(self, why: int = 0, servo: int = 0) -> None:
        was = self.armed or self.hold
        self.armed = False
        self._end_hold()
        self.latched |= why
        if servo and not self.fault_servo:
            self.fault_servo = servo
        if was:
            self._event("limp")

    def _respond(self, cmd, servo, status, val=0.0) -> None:
        pos = int(self.pos[servo - 1]) if 1 <= servo <= 12 else 0
        body = p.RSP.pack(p.MAGIC_RSP, cmd, servo, status, pos, 0, val)
        self._write(body + struct.pack("<H", p.crc16(body)))

    def _write(self, frame: bytes) -> bool:
        """Write a frame unless the host has stopped reading (the pty full for 20 ms: the frame is lost, as on a wire
        nobody reads) or has closed the port."""
        try:
            with self._wlock:
                if not select.select([], [self.master], [], 0.02)[1]:
                    self.lost += 1
                    return True
                os.write(self.master, frame)
            return True
        except OSError:
            return False

    # ---- receive: the parser task ----------------------------------------------------------------------------------
    def _valid_outside(self, magic: int, frame: bytes) -> bool:
        if magic == p.MAGIC_REQ:
            _, cmd, servo, _, _, _ = p.REQ.unpack(frame[:8])
            return cmd <= p.CMD_SAVE_OFFSETS and servo <= 12
        v = p.SET_ALL.unpack(frame[:34])
        return not (v[3] & ~0x7) and not (v[4] & ~0x0FFF)

    def _note(self) -> None:
        with self.lock:
            self.last_frame = time.monotonic()
            self.want = True

    def _wait_robot(self) -> bool:
        return self._ready_ev.wait(self.wait_s)

    def _task(self) -> None:
        while self._run:
            try:
                magic, frame = self._q.get(timeout=0.05)
            except queue.Empty:
                continue
            with self.lock:
                open_ = self.session or self.want
            if not open_ and not self._valid_outside(magic, frame):
                self.dropped += 1
                continue
            if magic == p.MAGIC_SET_ALL:
                if p.SET_ALL.unpack(frame[:34])[1] != p.VERSION:
                    continue
                self._note()
                self._handle_set_all(frame)
            else:
                self._note()
                self._handle_request(frame)

    def _handle_set_all(self, frame: bytes) -> None:
        v = p.SET_ALL.unpack(frame[:34])
        flags = v[3]
        if flags & p.SA_ARM and not flags & p.SA_DISARM:
            self._wait_robot()
        with self.lock:
            self.seq, self.enable, self.cap = v[2], v[4] & 0x0FFF, v[5]
            self.target = [float(x) for x in v[6:18]]
            self.frames.append(([int(x) for x in v[6:18]], flags, v[4], v[5]))
            self.last_set_all = time.monotonic()
            self.getup = False                            # the bit is not this firmware's
            if flags & p.SA_GETUP:
                self.getup_frames += 1
            if flags & p.SA_CLEAR:
                self.latched, self.fault_servo = 0, 0
            if flags & p.SA_DISARM:
                self._disarm()
            elif flags & p.SA_ARM:
                if self.latched & p.ST_FAULTS or not self.ready or self.refuse_arm:
                    self.latched |= p.ST_REJECTED
                elif not self.armed:
                    self.armed = True
                    self._end_hold()
                    self.latched &= ~(p.ST_WATCHDOG | p.ST_REJECTED)

    def _handle_request(self, frame: bytes) -> None:
        _, cmd, servo, pad, a1, a2 = p.REQ.unpack(frame[:8])
        self.requests.append((time.monotonic(), cmd, servo))
        ok_servo = 1 <= servo <= 12
        if cmd == p.CMD_IDLE:
            with self.lock:
                self._disarm()
            if not self._wait_robot():
                return self._respond(cmd, servo, 6)
            return self._respond(cmd, servo, 0)
        if cmd == p.CMD_PING:
            self._wait_robot()
            return self._respond(cmd, servo, 0)
        if cmd in (p.CMD_SET_POS, p.CMD_TORQUE) or self.armed:
            return self._respond(cmd, servo, 6)
        value = struct.unpack("<f", struct.pack("<I", a1 | a2 << 16))[0]
        if cmd == p.CMD_GET_OFFSET:
            if not ok_servo:
                return self._respond(cmd, servo, 1)
            return self._respond(cmd, servo, 0, self.offsets.get(servo, 0.0))
        if cmd == p.CMD_SET_OFFSET:
            if not ok_servo:
                return self._respond(cmd, servo, 1)
            if not -OFFSET_MAX_DEG <= value <= OFFSET_MAX_DEG:
                return self._respond(cmd, servo, 2)
            self.offsets[servo] = value
            return self._respond(cmd, servo, 0, value)
        if cmd == p.CMD_SAVE_OFFSETS:
            self.nvs.update(self.offsets)
            return self._respond(cmd, servo, 0, 12.0)
        if cmd == p.CMD_SET_SCALE:
            return self._respond(cmd, servo, 0 if a1 in (0, p.RANGE_DD) else 6, float(p.RANGE_DD))
        if cmd not in _NEEDS_BOARDS:
            return self._respond(cmd, servo, 5)
        if not self._wait_robot():
            return self._respond(cmd, servo, 6)
        if not ok_servo:
            return self._respond(cmd, servo, 1)
        prm = self.params[servo]
        if cmd in (p.CMD_SET_KP, p.CMD_SET_KD):
            prm[p.PARAM_ID["kp_position" if cmd == p.CMD_SET_KP else "kd_position"]] = value
            return self._respond(cmd, servo, 0, value)
        if cmd == p.CMD_GET_PARAM:
            return self._respond(cmd, servo, 0, prm[a1]) if a1 < N_PARAMS else self._respond(cmd, servo, 2)
        if cmd == p.CMD_SET_PARAM:
            if pad >= N_PARAMS:
                return self._respond(cmd, servo, 2)
            prm[pad] = value
            return self._respond(cmd, servo, 0, prm[pad])
        if cmd == p.CMD_GET_LIVE:
            if a1 > p.LIVE_SUPPLY_CURRENT_MA:
                return self._respond(cmd, servo, 2)
            return self._respond(cmd, servo, 0, self.temps_dc[servo - 1] / 10.0 if a1 == p.LIVE_TEMPERATURE_C else 0.0)
        return self._respond(cmd, servo, 0, 0.0)          # CMD_GET_STATUS

    # ---- the tick task ---------------------------------------------------------------------------------------------
    def _begin(self, now: float) -> None:
        self.session, self.ready, self._syncs = True, False, 0
        self._ready_ev.clear()
        self._take_until = now + self.take_s
        self.sessions += 1
        self.over_cur_s = [0.0] * 12
        self.over_temp_s = [0.0] * 12
        self._saved_params = {s: dict(v) for s, v in self.params.items()}
        self._event("session-start")

    def _end(self, now: float) -> bool:
        if now - self.last_frame <= self.release_s:
            return False
        self.want, self.ready = False, False
        self._ready_ev.clear()
        self.armed, self.hold = False, True
        self.latched, self.fault_servo, self.enable, self.cap = 0, 0, 0, 0
        self._event("limp")
        if self._saved_params is not None:
            for s, v in self._saved_params.items():
                self.params[s].update(v)
        self.pos = list(self.stand)                   # the board's own wake path: the legs glide into its stand
        self._event("re-stand")
        self.session = False
        self._event("session-end")
        return True

    def _guards(self, dt: float) -> None:
        cur = self.currents()
        trip, servo = 0, 0
        lim_ma, lim_s = self.guard_cur
        lim_dc, lim_t = self.guard_temp
        for i in range(12):
            if not (self.armed and self.enable >> i & 1):
                self.over_cur_s[i] = self.over_temp_s[i] = 0.0
                continue
            self.over_cur_s[i] = self.over_cur_s[i] + dt if abs(cur[i]) > lim_ma else 0.0
            t = self.temps_dc[i]
            self.over_temp_s[i] = self.over_temp_s[i] + dt if lim_dc < t < 1500 else 0.0
            if not trip and self.over_cur_s[i] > lim_s:
                trip, servo = p.ST_FAULT_CUR, i + 1
            if not trip and self.over_temp_s[i] > lim_t:
                trip, servo = p.ST_FAULT_TEMP, i + 1
        if trip and self.armed:
            self._disarm(trip, servo)

    def _state(self) -> bytes:
        self.before_tick()
        flags = (self.latched | (self.extra_flags & p.ST_BOARD_MISSING) | (p.ST_ARMED if self.armed else 0)
                 | (p.ST_IMU_OK if self.imu_ok else 0))
        body = p.STATE.pack(p.MAGIC_STATE, 1, self.seq, self.tick, int(time.monotonic() * 1e6) & 0xFFFFFFFF,
                            flags, self.fault_servo, 0x0F,
                            *[int(x) for x in self.pos], *self.currents(), *[int(t) for t in self.temps_dc],
                            *[int(v) for v in self.acc], *[int(v) for v in self.gyr], 0)
        return body + struct.pack("<H", p.crc16(body))

    def _loop(self) -> None:
        next_t = time.monotonic()
        t_prev = next_t
        hung_up = False
        while self._run:
            r, _, _ = select.select([] if hung_up else [self.master], [], [], max(0.0, next_t - time.monotonic()))
            if r:
                try:
                    data = os.read(self.master, 4096)
                except OSError:                       # the host closed the port: the board keeps ticking
                    hung_up, data = True, b""
                for magic, frame in self.parser.feed(data):
                    self._q.put((magic, frame))
            if time.monotonic() < next_t:
                continue
            next_t += self.tick_s
            with self.lock:
                now = time.monotonic()
                dt, t_prev = now - t_prev, now
                if not self.session:
                    if self.want:
                        self._begin(now)
                    continue
                if self._end(now):
                    continue
                if now < self._take_until:                # taking the robot: no tick, no STATE
                    continue
                if self.armed and now - self.last_set_all > self.watchdog_s:
                    self._disarm(p.ST_WATCHDOG)
                self._syncs += 1
                if not self.ready and self._syncs >= 2:
                    self.ready = True
                    self._ready_ev.set()
                    self._event("taken")
                self._guards(dt)
                if self.armed:
                    self.armed_seen.append((self.enable, list(self.target)))
                    self.caps_armed.add(self.cap)
                    for i in range(12):
                        if self.enable >> i & 1:
                            self.pos[i] += 0.5 * (self.target[i] - self.pos[i])
                if not hung_up and not self._write(self._state()):
                    hung_up = True
                self.tick += 1

    def close(self) -> None:
        self._run = False
        self._worker.join(timeout=2.0)
        super().close()
