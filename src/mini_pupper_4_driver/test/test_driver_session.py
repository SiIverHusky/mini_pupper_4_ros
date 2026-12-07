# SPDX-License-Identifier: Apache-2.0
"""The driver core against a board with the robot firmware's session rules (fake_firmware_dev.FakeSessionRobot), and the
firmware-style detection, the keepalive, the e-stop and release, the contract choice on both fakes."""
import os
import threading
import time

import numpy as np
import pytest
from conftest import C, MOUNT
from fake_firmware_dev import FakeSessionRobot

from mini_pupper_4_driver import core as dc
from mp4_rl.deploy.mp4link import protocol as p
from mp4_rl.deploy.mp4link.link import Link, LinkError
from mp4_rl.deploy.runner import runner as rn

M = dc.JointMap(C)
STAND_Q = M.joint_from_dd(C.stand_dd)
SOAK_S = float(os.environ.get("DRIVER_SOAK_S", "15"))


def feed(core, seconds, state=None, q=None, period=0.01):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        core.set_targets(dc.JOINT_NAMES, q) if q is not None else core.set_targets({})
        if state is not None:
            core.set_locomotion_state(state)
        time.sleep(period)


def wait_for(cond, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.005)
    return cond()


def first_arm(frames):
    return next(i for i, f in enumerate(frames) if f[1] & p.SA_ARM)


# ---- the fake's own rules ----------------------------------------------------------------------------------------------
def test_fake_is_silent_until_a_frame_then_holds_and_ends_the_session():
    f = FakeSessionRobot(C, MOUNT, rn.IDENTIFIED, release_s=0.5)
    link = Link(f.port)
    try:
        with pytest.raises(LinkError):
            link.wait_state(0.4)
        assert f.names() == [] and f.dropped == 0
        link.set_all([1550] * 12, enable=0, flags=p.SA_GETUP, cur_cap_ma=0)     # invalid outside a session: dropped
        with pytest.raises(LinkError):
            link.wait_state(0.4)
        assert f.dropped == 1 and f.names() == []
        link.set_all([1550] * 12, enable=0, flags=0, cur_cap_ma=0)
        st = link.wait_state(1.0)
        assert f.mode() == "hold" and not st.flags & (p.ST_GETUP | p.ST_RANGE | p.ST_HOT)
        assert wait_for(lambda: f.names()[:2] == ["session-start", "taken"], 0.1)
        assert link.get_param(1, "range_position_deg") == pytest.approx(310.0)
        f.pos[0] += 300                                    # moved while holding
        assert wait_for(lambda: "session-end" in f.names(), 1.5)
        assert f.names()[-3:] == ["limp", "re-stand", "session-end"] and f.pos[0] == f.stand[0]
        n = link.n_states
        time.sleep(0.2)
        assert link.n_states == n                          # no STATE outside a session
    finally:
        link.close()
        f.close()


def test_fake_answers_late_while_taking_the_robot_and_the_late_answer_mispairs():
    """A request sent while the board takes the robot is answered late; the host's next request to the same servo with
    the same command takes that answer (no parameter id in a response)."""
    f = FakeSessionRobot(C, MOUNT, rn.IDENTIFIED, take_s=0.8)
    link = Link(f.port)
    try:
        f.params[1][p.PARAM_ID["kp_position"]], f.params[1][p.PARAM_ID["kd_position"]] = 11.0, 22.0
        with pytest.raises(LinkError):
            link.request(p.CMD_GET_PARAM, 1, p.PARAM_ID["kp_position"], timeout=0.3, retries=1)
        time.sleep(0.45)                                   # the board has the robot now
        got = link.get_param(1, "kd_position")
        assert got == 11.0                                 # kp's late answer taken for kd
    finally:
        link.close()
        f.close()


def test_fake_current_and_temperature_guards_on_armed_servos():
    f = FakeSessionRobot(C, MOUNT, rn.IDENTIFIED)
    link = Link(f.port)
    try:
        link.set_all([1550] * 12, enable=0, flags=0, cur_cap_ma=0)
        link.wait_state(1.0)
        time.sleep(0.3)
        for name, set_hot, flag, dwell in (("current", lambda: setattr(f, "current_fn", lambda i, a, b: 600 * (i == 4)),
                                            p.ST_FAULT_CUR, 0.5),
                                           ("temperature", lambda: f.temps_dc.__setitem__(2, 610), p.ST_FAULT_TEMP, 1.0)):
            f.current_fn, f.temps_dc[2] = None, 315
            link.set_all(f.pos, enable=0x0FFF, flags=p.SA_ARM | p.SA_CLEAR, cur_cap_ma=2000)
            assert wait_for(lambda: f.armed, 0.5), name
            set_hot()
            t0 = time.monotonic()
            while f.armed and time.monotonic() - t0 < dwell + 0.5:
                link.set_all(f.pos, enable=0x0FFF, flags=0, cur_cap_ma=2000)
                time.sleep(0.01)
            took = time.monotonic() - t0
            assert not f.armed and f.latched & flag and dwell - 0.05 < took < dwell + 0.2, (name, took)
            assert f.mode() == "limp"
    finally:
        link.close()
        f.close()


# ---- the firmware style ----------------------------------------------------------------------------------------------
def test_streaming_style_found_and_nothing_sent_in_publish_only(robot, make_core):
    core = make_core()
    core.start(publish_only=True)
    assert core.firmware_style == dc.STREAMING and robot.frames == [] and core.n_keepalive == 0
    time.sleep(0.3)
    assert robot.frames == []


def test_session_publish_only_soak_state_rate_and_the_session_never_ends(session_robot, make_session_core):
    """Time scale 4: the session ends 0.5 s after the last frame here (2 s on the board), over ``SOAK_S`` (15 s, as 60 s
    at the board's 2 s)."""
    f = session_robot
    f.release_s = 0.5
    core = make_session_core()
    core.start(publish_only=True)
    assert core.firmware_style == dc.SESSION
    assert core.getup_note == "not probed (publish-only)" and not core.warnings, core.warnings
    n0, k0, t0 = core.frames_processed, len(f.frames), time.monotonic()
    time.sleep(SOAK_S)
    dt = time.monotonic() - t0
    rate, ka = (core.frames_processed - n0) / dt, (len(f.frames) - k0) / dt
    assert rate >= 150, rate
    assert ka >= 20, ka
    assert f.names().count("session-start") == 1 and "session-end" not in f.names() and "re-stand" not in f.names()
    assert f.mode() == "hold" and f.armed_seen == []
    assert all(fr[1] == 0 and fr[2] == 0 and fr[3] == 0 for fr in f.frames)          # only the disarmed keepalive
    assert not {c for _, c, _ in f.requests} & {p.CMD_SET_PARAM, p.CMD_SET_OFFSET, p.CMD_SAVE_OFFSETS, p.CMD_IDLE,
                                                 p.CMD_SET_POS, p.CMD_TORQUE, p.CMD_SET_KP, p.CMD_SET_KD}
    st = core.state()
    assert st.imu_ok and np.allclose(st.accel, (0, 0, dc.G_MPS2), atol=0.02)


def test_session_first_request_waits_out_the_take(session_robot, make_session_core):
    """A board that takes 0.8 s to take the robot: the warm-up (1 s from the opening frame) keeps every request after it,
    so no answer comes late and the read-only checks read every value."""
    f = session_robot
    f.take_s = 0.8
    core = make_session_core(warm_s=1.0)
    core.start(publish_only=True)
    first_req = min(t for t, _, _ in f.requests)
    t_open = next(t for n, t in f.events if n == "session-start")
    assert first_req - t_open >= 0.95 and not core.warnings, core.warnings


# ---- arming on the session style -------------------------------------------------------------------------------------
def test_session_arm_never_disarms_before_the_first_arm_and_no_getup_probe(session_robot, make_session_core):
    f = session_robot
    core = make_session_core()
    core.start(publish_only=False)
    assert core.streaming and f.armed
    i = first_arm(f.frames)
    before = f.frames[:i]
    assert before and all(fr[1] == 0 and fr[2] == 0 for fr in before)              # keepalive only: no SA_DISARM
    arm_t = [t for n, t in f.events if n == "hold-end"][0]
    assert not [t for t, c, _ in f.requests if c == p.CMD_IDLE and t < arm_t]       # no IDLE before the arm either
    assert "limp" not in f.names()                                                   # held, then armed: never limp
    assert f.getup_frames == 0 and core.getup_available is False
    assert any("session-style firmware: no get-up mode" in w for w in core.warnings)


def test_session_arm_stream_stop_then_limp_and_the_session_kept(session_robot, make_session_core):
    f = session_robot
    core = make_session_core()
    core.start(publish_only=False)
    feed(core, 0.5, q=STAND_Q + 0.05)
    assert f.frames[-1][0] == M.dd_from_joint(STAND_Q + 0.05).astype(int).tolist() and f.armed
    assert core.stop() == "stop: stop" and not f.armed and f.mode() == "limp"
    n = len(f.frames)
    time.sleep(3.0)
    assert "session-end" not in f.names() and "re-stand" not in f.names()
    tail = f.frames[n:]
    assert len(tail) >= 60 and all(fr[1] == 0 and fr[2] == 0 for fr in tail)        # the keepalive again
    assert f.mode() == "limp"


def test_session_getup_request_goes_limp(session_robot, make_session_core):
    f = session_robot
    core = make_session_core()
    core.start(publish_only=False)
    feed(core, 0.2, state="walking")
    t0 = time.monotonic()
    while core.streaming and time.monotonic() < t0 + 1.0:
        core.set_targets({})
        core.set_locomotion_state("getting_up")
        time.sleep(0.005)
    assert core.stop_reason.startswith("disarm: get-up requested") and not f.armed and f.getup_frames == 0


def test_session_firmware_guard_trip_goes_limp(session_robot, make_session_core):
    f = session_robot
    core = make_session_core()
    core.start(publish_only=False)
    f.current_fn = lambda i, a, b: 700 if i == 7 else 100
    t0 = time.monotonic()
    while core.streaming and time.monotonic() < t0 + 2.0:
        feed(core, 0.02)
    assert core.stop_reason.startswith("disarm: link: the firmware is not armed"), core.stop_reason
    assert f.latched & p.ST_FAULT_CUR and f.fault_servo == 8 and f.mode() == "limp"


# ---- the e-stop and release ------------------------------------------------------------------------------------------
def test_session_estop_stays_limp_until_release(session_robot, make_session_core):
    f = session_robot
    core = make_session_core()
    core.start(publish_only=False)
    feed(core, 0.2, q=STAND_Q + 0.03)
    t0 = time.monotonic()
    core.estop()
    assert wait_for(lambda: not f.armed, 0.05) and time.monotonic() - t0 < 0.05
    assert wait_for(lambda: not core.streaming, 1.0) and core.stop_reason == "e-stop"
    n = len(f.frames)
    time.sleep(5.5)
    assert "re-stand" not in f.names() and "session-end" not in f.names() and f.mode() == "limp"
    tail = f.frames[n:]
    assert len(tail) >= 5.0 * 20 and all(fr[1] == 0 and fr[2] == 0 for fr in tail)
    assert core.release().startswith("released") and core.status()["released"]
    t_rel = time.monotonic()
    assert wait_for(lambda: "re-stand" in f.names(), 3.0)
    t_up = next(t for n_, t in f.events if n_ == "re-stand")
    assert 1.9 < t_up - t_rel < 2.6
    assert f.names()[-3:] == ["limp", "re-stand", "session-end"]


def test_estop_is_latched_arming_again_is_refused(session_robot, make_session_core):
    f = session_robot
    core = make_session_core()
    core.start(publish_only=False)
    feed(core, 0.2, q=STAND_Q + 0.03)
    core.estop()
    assert wait_for(lambda: not core.streaming, 1.0)
    from mini_pupper_4_driver.core import Refused
    try:
        core.arm()
        raised = False
    except Refused as exc:
        raised = "e-stopped" in str(exc)
    assert raised and not f.armed


def test_release_is_refused_while_streaming(session_robot, make_session_core):
    core = make_session_core()
    core.start(publish_only=False)
    assert core.release().startswith("streaming")
    core.estop()


def test_close_after_estop_logs_the_stand_up(session_robot, make_session_core):
    core = make_session_core()
    core.start(publish_only=True)
    core.close()
    assert any("stands the robot up by itself" in w for w in core.warnings)
    assert wait_for(lambda: "re-stand" in session_robot.names(), 3.0)


@pytest.mark.parametrize("style", ["streaming", "session"])
def test_estop_during_a_graceful_stop_acts_within_0_1_s(style, request, monkeypatch):
    f = request.getfixturevalue("robot" if style == "streaming" else "session_robot")
    core = request.getfixturevalue("make_core" if style == "streaming" else "make_session_core")()
    monkeypatch.setattr(rn, "HOLD_AFTER_S", 2.0)
    core.start(publish_only=False)
    feed(core, 0.2, q=STAND_Q + 0.05)
    th = threading.Thread(target=core.stop, kwargs={"wait": True}, daemon=True)
    th.start()
    time.sleep(0.6)                                       # in the 1 s ramp to the stand
    assert core.streaming and f.armed
    n = len(f.frames)
    t0 = time.monotonic()
    core.estop()
    assert wait_for(lambda: any(fr[1] & p.SA_DISARM for fr in f.frames[n:]), 0.1)
    assert time.monotonic() - t0 < 0.1 and wait_for(lambda: not f.armed, 0.1)
    th.join(2.0)
    assert not th.is_alive() and not core.streaming and not f.armed


# ---- the contract ----------------------------------------------------------------------------------------------------
def test_resolve_contract(tmp_path):
    from conftest import TEST_CONTRACT_JSON
    from mp4_rl.common.policy import CONTRACT_JSON
    walker = tmp_path / "walker"
    walker.mkdir()
    (walker / dc.WALKER_CONTRACT).write_bytes(TEST_CONTRACT_JSON.read_bytes())
    path, sha = dc.resolve_contract()
    assert path == CONTRACT_JSON and sha == dc.sha256_file(CONTRACT_JSON)
    path, sha = dc.resolve_contract("", str(walker))
    assert path == walker / dc.WALKER_CONTRACT and sha == dc.sha256_file(TEST_CONTRACT_JSON)
    assert dc.resolve_contract(str(TEST_CONTRACT_JSON), str(walker))[0] == TEST_CONTRACT_JSON       # same sha: fine
    with pytest.raises(dc.Refused, match="is not the walker's"):
        dc.resolve_contract(str(CONTRACT_JSON), str(walker))
    with pytest.raises(dc.Refused, match="walker_policy_dir"):
        dc.resolve_contract("", str(tmp_path / "none"))
    with pytest.raises(dc.Refused, match="contract: no"):
        dc.resolve_contract(str(tmp_path / "none.json"))
