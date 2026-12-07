# SPDX-License-Identifier: Apache-2.0
"""The driver core against the runner's fake ESP32 on a pty (tests/cpu/fake_esp32.py): refusals, streaming, stops, the
get-up, the e-stop, publish-only, the record."""
import math
import time

import numpy as np
import pytest
from conftest import C
from fake_esp32 import roll

from mini_pupper_4_driver import core as dc
from mp4_rl.deploy.mp4link import protocol as p
from mp4_rl.deploy.runner import runner as rn

M = dc.JointMap(C)
STAND_Q = M.joint_from_dd(C.stand_dd)


def feed(core, seconds, state=None, q=None, period=0.01):
    """A locomotion node: every ``period`` the targets (``q``, default the current ones) and ``state``."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if q is not None:
            core.set_targets(dc.JOINT_NAMES, q)
        else:
            core.set_targets({})
        if state is not None:
            core.set_locomotion_state(state)
        time.sleep(period)


def armed(core):
    core.start(publish_only=False)
    assert core.streaming


def wait_stopped(core, timeout=5.0):
    end = time.monotonic() + timeout
    while core.streaming and time.monotonic() < end:
        time.sleep(0.005)
    assert not core.streaming
    return core.stop_reason


def getup_bit(frames):
    return [bool(f[1] & p.SA_GETUP) for f in frames]


# ---- publish-only ----------------------------------------------------------------------------------------------------
def test_publish_only_never_sends_a_set_all_nor_writes(robot, make_core, monkeypatch):
    cmds = []
    real = robot._request

    def spy(frame):
        cmds.append(p.REQ.unpack(frame[:8])[1])
        real(frame)
    monkeypatch.setattr(robot, "_request", spy)
    core = make_core()
    core.start(publish_only=True)
    with pytest.raises(dc.Refused):
        core.arm()
    core.set_targets(dc.JOINT_NAMES, STAND_Q + 0.2)
    core.set_locomotion_state("getting_up")
    time.sleep(0.5)
    assert robot.frames == [] and robot.armed_seen == [] and not robot.armed
    assert not set(cmds) & {p.CMD_SET_PARAM, p.CMD_SET_OFFSET, p.CMD_SAVE_OFFSETS, p.CMD_SET_POS, p.CMD_TORQUE}
    assert core.n_sent == 0 and core.getup_available is None
    st = core.state()
    assert st is not None and st.imu_ok and not st.armed
    assert np.abs(st.position - M.joint_from_dd(robot.pos)).max() < 1e-9      # the fake's joints, as URDF radians
    assert np.allclose(st.accel, (0, 0, dc.G_MPS2), atol=0.02) and np.allclose(st.gyro, 0, atol=1e-9)
    assert np.allclose(st.orientation, (1, 0, 0, 0), atol=1e-6)
    assert st.velocity.shape == (12,) and np.allclose(st.velocity, 0, atol=1e-9)


def test_publish_only_reports_what_arming_would_refuse(robot, make_core):
    robot.offsets[3] += 1.5
    core = make_core()
    core.start(publish_only=True)
    assert any("arming would be refused" in w for w in core.warnings)
    assert robot.frames == []


# ---- the attitude: a 30 deg nose-down pitch --------------------------------------------------------------------------
def test_pitch_30_nose_down(robot, make_core):
    core = make_core()
    core.start(publish_only=True)                    # bias measured over the first second, the robot still
    gyro_y = []
    robot.script_at = 0
    robot.script = roll([(0.5, 30.0), (5.0, 30.0)], axis="pitch")
    t_end = time.monotonic() + 1.5
    while time.monotonic() < t_end:
        st = core.wait_state(timeout=0.1)
        if time.monotonic() < t_end - 1.2:
            gyro_y.append(st.gyro.copy())
        time.sleep(0.004)
    w, x, y, z = core.state().orientation
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))))
    roll_deg = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    assert abs(pitch - 30.0) < 2.0 and abs(roll_deg) < 2.0
    g = np.array(gyro_y)
    moving = g[np.abs(g[:, 1]) > 0.5]
    assert len(moving) and np.allclose(moving[:, 1], math.radians(60.0), atol=0.01)      # 30 deg in 0.5 s, on body y
    assert np.abs(moving[:, [0, 2]]).max() < 1e-3


# ---- refusals --------------------------------------------------------------------------------------------------------
def refused(core, text):
    with pytest.raises(dc.Refused) as e:
        core.start(publish_only=False)
    assert text in str(e.value), str(e.value)
    assert not core.streaming


def test_refuses_a_gain_not_read_back(robot, make_core, monkeypatch):
    real = robot._request

    def other(frame):
        _, cmd, sid, pad, _, _ = p.REQ.unpack(frame[:8])
        if cmd == p.CMD_SET_PARAM and pad == p.PARAM_ID["kp_position"] and sid == 7:
            frame = p.pack_request(cmd, sid, *p.float_args(40.0), pad=pad)
        real(frame)
    monkeypatch.setattr(robot, "_request", other)
    refused(make_core(), "servo 7 kp_position = 40, not 80 after writing it")
    assert not robot.armed_seen


def test_refuses_an_offset_1_5_deg_off(robot, make_core):
    robot.offsets[5] += 1.5
    refused(make_core(), "deploy the contract made from this calibration")
    assert not robot.armed_seen


def test_an_offset_0_5_deg_off_warns_and_arms(robot, make_core):
    robot.offsets[5] += 0.5
    core = make_core()
    armed(core)
    assert any("offsets" in w for w in core.warnings)


def test_refuses_a_latched_fault_on_a_hot_robot_then_clear_arms(robot, make_core):
    robot.latched, robot.fault_servo = p.ST_FAULT_TEMP, 2
    robot.temps_dc = [315] * 11 + [580]
    first = make_core()
    refused(first, "rest limp")
    assert not robot.armed_seen
    first.close()                                     # the port is opened exclusively
    core = make_core(clear=True)
    armed(core)
    assert robot.latched == 0


def test_clears_a_latched_guard_fault_once_the_robot_is_cool(robot, make_core):
    robot.latched, robot.fault_servo = p.ST_FAULT_CUR, 2
    core = make_core()
    armed(core)
    assert robot.latched == 0


def test_refuses_a_board_fault(robot, make_core):
    robot.latched, robot.fault_servo = p.ST_FAULT_BOARD, 2
    refused(make_core(), "look at the board")
    assert not robot.armed_seen


def test_arm_request_after_a_publish_only_start(robot, make_core):
    core = make_core()
    core.start(publish_only=True)
    assert not robot.armed_seen and core.publish_only
    core.arm_request()
    assert core.streaming and robot.armed_seen and not core.publish_only
    core.set_targets({})
    core.stop()


def test_a_servo_above_the_backstop_goes_limp_while_holding(robot, make_core):
    core = make_core()
    core.start(publish_only=True)
    robot.temps_dc = [315] * 11 + [810]
    deadline = time.monotonic() + 3.0
    while not core._estopped and time.monotonic() < deadline:
        time.sleep(0.05)
    assert core._estopped and any("limp" in w for w in core.warnings)
    assert core.status()["temp_max_c"] == 81.0 and core.status()["temp_max_servo"] == 12


def test_refuses_without_imu(robot, make_core):
    robot.imu_ok = False
    refused(make_core(), "IMU absent")
    assert not robot.armed_seen


def test_a_refused_arm_goes_limp(robot, make_core):
    robot.refuse_arm = True
    refused(make_core(), "the firmware is not armed")
    assert not robot.armed_seen and robot.frames[-1][1] & p.SA_DISARM


def test_refuses_a_moving_robot_gyro_bias(robot, make_core):
    robot.set_body_imu((0, 0, 1000), (0.05, 0, 0))
    refused(make_core(), "keep the robot still")
    assert not robot.armed_seen


# ---- streaming -------------------------------------------------------------------------------------------------------
def test_armed_one_set_all_per_state_cap_2000_no_watchdog(robot, make_core):
    core = make_core()
    armed(core)
    n0, t0 = len(robot.frames), robot.tick
    feed(core, 1.0)
    n, t = len(robot.frames) - n0, robot.tick - t0
    assert 0.9 * t <= n <= t + 1, (n, t)
    assert robot.caps_armed == {rn.CAP_MA} and not robot.latched & p.ST_WATCHDOG and robot.armed
    assert all(f[2] == 0x0FFF and f[3] == rn.CAP_MA and not f[1] & p.SA_GETUP for f in robot.frames[n0:])
    assert core.stop() == "stop: stop" and robot.frames[-1][1] & p.SA_DISARM and not robot.armed
    assert not robot.latched & p.ST_WATCHDOG


def test_the_first_frame_arms_and_the_ramp_ends_at_the_stand(robot, make_core):
    core = make_core()
    armed(core)
    armed_frames = [f for f in robot.frames if f[2] == 0x0FFF]
    assert armed_frames[0][1] & p.SA_ARM and not any(f[1] & p.SA_ARM for f in armed_frames[1:])
    assert core.runner.last_dd.tolist() == list(C.stand_dd)


# ---- targets ---------------------------------------------------------------------------------------------------------
def test_targets_reach_the_wire_and_a_missing_joint_keeps_its_last_target(robot, make_core):
    core = make_core()
    armed(core)
    a = STAND_Q + np.array([0.05, -0.1, 0.1] * 4)
    feed(core, 0.3, q=a)
    assert robot.frames[-1][0] == M.dd_from_joint(a).astype(int).tolist()
    # half the joints only: the other half keep a, not the measured angle (the fake's joints lag their targets)
    b = a.copy()
    b[::2] += 0.08
    end = time.monotonic() + 0.3
    while time.monotonic() < end:
        core.set_targets([dc.JOINT_NAMES[i] for i in range(0, 12, 2)], b[::2])
        time.sleep(0.01)
    assert robot.frames[-1][0] == M.dd_from_joint(b).astype(int).tolist()
    assert np.array_equal(core.targets(), b)


def test_a_target_jump_is_clamped_to_20_deg_per_frame(robot, make_core):
    core = make_core()
    armed(core)
    n0 = len(robot.frames)
    feed(core, 0.2, q=STAND_Q + np.r_[0.0, 1.0, 0.0, [0.0] * 9])
    d = np.diff(np.array([f[0] for f in robot.frames[n0 - 1:]]), axis=0)
    assert np.abs(d).max() <= 200 and np.abs(d).max() > 100


def test_a_target_near_a_track_end_goes_limp(robot, make_core):
    core = make_core()
    armed(core)
    q = STAND_Q.copy()
    q[0] = M.joint_from_dd(np.r_[100.0, C.stand_dd[1:]])[0]          # 10 deg from the track end
    feed(core, 0.5, q=q)
    assert wait_stopped(core).startswith("disarm: target check")
    assert robot.frames[-1][1] & p.SA_DISARM and not robot.armed


def test_a_non_finite_target_stops_gracefully(robot, make_core):
    core = make_core()
    armed(core)
    q = STAND_Q.copy()
    q[4] = float("nan")
    core.set_targets(dc.JOINT_NAMES, q)
    n0 = len(robot.frames)
    assert wait_stopped(core).startswith("stop: non-finite target")
    assert len(robot.frames) - n0 >= 40 and robot.frames[-1][1] & p.SA_DISARM   # the ramp, the hold, then DISARM


# ---- trajectories stop -----------------------------------------------------------------------------------------------
def test_trajectories_stopping_ramp_hold_disarm_no_watchdog(robot, make_core):
    core = make_core()
    armed(core)
    feed(core, 0.3, q=STAND_Q + 0.05)
    t_stop = time.monotonic()
    n0 = len(robot.frames)
    reason = wait_stopped(core)
    took = time.monotonic() - t_stop
    assert reason == "stop: no trajectory for 0.5 s"
    tail = robot.frames[n0:]
    assert tail[-1][1] & p.SA_DISARM and tail[-1][2] == 0 and not any(f[1] & p.SA_DISARM for f in tail[:-1])
    ramp_hold = [f for f in tail if f[2] == 0x0FFF]
    assert ramp_hold[-1][0] == list(C.stand_dd) and len(ramp_hold) > 100        # 0.5 s held, 1 s ramp + 0.2 s hold
    assert 1.6 < took < 2.5 and not robot.latched & p.ST_WATCHDOG and not robot.armed


def test_no_first_trajectory_ends_after_its_timeout(robot, make_core):
    core = make_core(first_traj_timeout_s=0.3)
    armed(core)
    assert wait_stopped(core).startswith("stop: no trajectory within 0.3 s")
    assert not robot.latched & p.ST_WATCHDOG


# ---- the get-up ------------------------------------------------------------------------------------------------------
def test_getup_flag_on_every_frame_through_the_fallen_phase(robot, make_core):
    core = make_core()
    armed(core)
    assert core.getup_available
    feed(core, 0.2, state="standing")
    n_walk = len(robot.frames)
    feed(core, 0.05, state="getting_up")
    n0 = len(robot.frames)
    feed(core, 0.3, state="fallen")                  # the get-up's lying phase (tilt > 60 deg)
    feed(core, 0.3, state="getting_up")
    feed(core, 0.2, state="fallen")
    n1 = len(robot.frames)
    feed(core, 0.2, state="standing")
    n2 = len(robot.frames)
    assert not any(getup_bit(robot.frames[:n_walk])[-20:])
    bits = getup_bit(robot.frames[n_walk:n1])
    assert all(bits[bits.index(True):]) and all(getup_bit(robot.frames[n0:n1]))
    assert n1 - n0 > 120
    assert not any(getup_bit(robot.frames[n1 + 10:n2]))       # handed back: standing within the 0.1 s freshness
    assert core.streaming and core.getups == 1 and robot.armed


def test_getup_flag_held_through_a_short_state_gap_then_limp_when_lost(robot, make_core):
    core = make_core()
    armed(core)
    feed(core, 0.2, state="getting_up")
    n0 = len(robot.frames)
    feed(core, 0.3)                                   # trajectories go on, no state for 0.3 s: held
    assert all(getup_bit(robot.frames[n0:]))
    reason = wait_stopped(core)                       # no state for 0.5 s: limp
    assert reason.startswith("disarm: locomotion/state lost")
    assert robot.frames[-1][1] & p.SA_DISARM and not robot.armed


def test_no_echo_firmware_disables_the_getup_and_sends_no_getup_frame(robot, make_core):
    robot.echo = False
    core = make_core()
    armed(core)
    assert core.getup_available is False and any("get-up disabled" in w for w in core.warnings)
    probe = [f for f in robot.frames if f[1] & p.SA_GETUP]
    assert len(probe) == 1 and probe[0][2] == 0 and probe[0][1] & p.SA_DISARM and not probe[0][1] & p.SA_ARM
    n0 = len(robot.frames)
    t0 = time.monotonic()
    while core.streaming and time.monotonic() < t0 + 1.0:
        core.set_targets({})
        core.set_locomotion_state("getting_up")
        time.sleep(0.005)
    assert core.stop_reason.startswith("disarm: get-up requested") and time.monotonic() - t0 < 0.1
    assert not any(getup_bit(robot.frames[n0:])) and robot.frames[-1][1] & p.SA_DISARM and not robot.armed
    assert robot.getup_frames == 1


def test_echo_lost_in_a_getup_goes_limp_within_0_25_s_and_disables(robot, make_core):
    core = make_core()
    armed(core)
    feed(core, 0.2, state="getting_up")
    robot.echo = False
    t0 = time.monotonic()
    end = t0 + 1.0
    while core.streaming and time.monotonic() < end:
        core.set_targets({})
        core.set_locomotion_state("getting_up")
        time.sleep(0.005)
    took = time.monotonic() - t0
    assert core.stop_reason.startswith("disarm: get-up: the firmware did not echo") and took < 0.25
    assert core.getup_available is False and robot.frames[-1][1] & p.SA_DISARM and not robot.armed


def test_a_stop_in_a_getup_goes_limp_never_a_ramp(robot, make_core):
    core = make_core()
    armed(core)
    feed(core, 0.2, state="fallen")
    n0 = len(robot.frames)
    reason = core.stop()
    assert reason == "stop: stop (in a get-up: limp)"
    tail = robot.frames[n0:]
    assert len(tail) <= 3 and tail[-1][1] & p.SA_DISARM and not robot.armed


def test_a_walker_that_gives_up_goes_limp(robot, make_core):
    """The walker's LIMP: locomotion/state stays fallen, trajectories stop: the timeout in a get-up is limp."""
    core = make_core()
    armed(core)
    feed(core, 0.3, state="fallen")
    n0 = len(robot.frames)
    end = time.monotonic() + 1.0
    while core.streaming and time.monotonic() < end:
        core.set_locomotion_state("fallen")
        time.sleep(0.01)
    assert core.stop_reason == "stop: no trajectory for 0.5 s (in a get-up: limp)"
    assert len([f for f in robot.frames[n0:] if f[2] == 0x0FFF]) < 120          # no 1 s ramp
    assert robot.frames[-1][1] & p.SA_DISARM and not robot.armed


def test_getup_cap(robot, make_core):
    core = make_core(getup_cap_s=0.4)
    armed(core)
    end = time.monotonic() + 1.0
    while core.streaming and time.monotonic() < end:
        feed(core, 0.02, state="getting_up")
    assert core.stop_reason == "disarm: get-up: longer than 0.4 s"


def test_getup_off_by_configuration_sends_no_probe(robot, make_core):
    core = make_core(getup="off")
    armed(core)
    assert core.getup_available is False and robot.getup_frames == 0


# ---- the e-stop ------------------------------------------------------------------------------------------------------
def test_estop_disarm_and_idle_within_10_ms(robot, make_core, monkeypatch):
    seen = {}
    real_set_all, real_request = robot._set_all, robot._request

    def set_all(frame):
        if p.SET_ALL.unpack(frame[:34])[3] & p.SA_DISARM:
            seen.setdefault("disarm", time.monotonic())
        real_set_all(frame)

    def request(frame):
        if p.REQ.unpack(frame[:8])[1] == p.CMD_IDLE:
            seen.setdefault("idle", time.monotonic())
        real_request(frame)
    core = make_core()
    armed(core)
    feed(core, 0.2, q=STAND_Q + 0.03)
    seen.clear()
    monkeypatch.setattr(robot, "_set_all", set_all)
    monkeypatch.setattr(robot, "_request", request)
    t0 = time.monotonic()
    core.estop()
    assert seen["disarm"] - t0 < 0.010 and seen["idle"] - t0 < 0.010, {k: v - t0 for k, v in seen.items()}
    n = len(robot.frames)
    feed(core, 0.2, q=STAND_Q)
    assert wait_stopped(core) == "e-stop"
    assert len(robot.frames) == n and not robot.armed and robot.frames[-1][1] & p.SA_DISARM


# ---- the record ------------------------------------------------------------------------------------------------------
def test_record_indices_stay_correct_over_a_long_run(robot, make_core, monkeypatch):
    """keep_frames 32 over 3 s (600+ frames): the record drops old frames, while the runner's absolute indices
    (``_rec_i``, ``feed_imu``) and the driver's own feed every tick once, in order."""
    core = make_core(keep_frames=32)
    ticks = []
    armed(core)
    real = core.runner.imu_update

    def spy(s):
        ticks.append(int(s.tick))
        real(s)
    monkeypatch.setattr(core.runner, "imu_update", spy)
    f0 = core.frames_processed
    t0 = robot.tick
    feed(core, 3.0, q=STAND_Q)
    rec = core.link.record
    assert rec.dropped > 500 and rec.lost == 0
    d = np.diff(ticks)
    assert len(ticks) > 500 and d.min() >= 1 and d.max() <= 2      # in order, never twice (a 2: the runner's own race)
    assert core.runner._rec_i <= len(rec) <= core.runner._rec_i + 3
    assert core.frames_processed - f0 >= robot.tick - t0 - 3 and core._ob.missing == 0
    assert core.status()["record_lost"] == 0
    assert core.stop() == "stop: stop"
