# SPDX-License-Identifier: Apache-2.0
"""state_publisher.py without ROS: the frame format, the ROS arguments the child gets, and that the driver's side never
waits for the child (a child that does not read, a child that has ended)."""
import subprocess
import sys
import time
from types import SimpleNamespace

import numpy as np

from mini_pupper_4_driver import core as dc
from mini_pupper_4_driver import state_publisher as sp


def _state(tick=7):
    return dc.DriverState(tick=tick, seq=1, stamp=time.monotonic() - 0.002, position=np.arange(12) * 0.1,
                          velocity=np.arange(12) * -0.2, imu_ok=True, imu_stamp=time.monotonic() - 0.003,
                          gyro=np.array([0.1, 0.2, 0.3]), accel=np.array([0.0, 0.1, 9.8]),
                          orientation=(0.9, 0.1, 0.2, 0.3), flags=0, armed=True, getup_echo=False)


class _Msg:
    def __init__(self):
        v = lambda: SimpleNamespace(x=0.0, y=0.0, z=0.0)       # noqa: E731
        self.header = SimpleNamespace(stamp=None, frame_id="")
        self.orientation = SimpleNamespace(w=1.0, x=0.0, y=0.0, z=0.0)
        self.angular_velocity, self.linear_acceleration = v(), v()


class _Time:
    def __init__(self, nanoseconds):
        self.ns = nanoseconds

    def to_msg(self):
        return self.ns


def _publish(frame):
    js, imu = [], []
    sp.publish_frame(frame, dc.JOINT_NAMES, SimpleNamespace(publish=js.append), SimpleNamespace(publish=imu.append),
                     _Msg, _Msg, _Time)
    return js, imu


def test_a_frame_carries_the_state_and_its_stamps():
    st = _state()
    frame = sp.pack(st, with_imu=True)
    assert len(frame) == sp.FRAME.size < 4096                    # one pipe write, whole or not at all
    (js,), (imu,) = _publish(frame)
    assert js.name == dc.JOINT_NAMES and np.allclose(js.position, st.position) and np.allclose(js.velocity, st.velocity)
    assert abs(js.header.stamp - (time.time_ns() - 2e6)) < 5e6
    assert imu.header.frame_id == "imu_link" and abs(imu.header.stamp - (time.time_ns() - 3e6)) < 5e6
    o = imu.orientation
    assert (o.w, o.x, o.y, o.z) == (0.9, 0.1, 0.2, 0.3)
    assert (imu.angular_velocity.x, imu.angular_velocity.z, imu.linear_acceleration.z) == (0.1, 0.3, 9.8)
    js, imu = _publish(sp.pack(st, with_imu=False))
    assert len(js) == 1 and imu == []


def test_the_child_gets_the_ros_arguments_without_the_node_name():
    argv = ["driver", "--ros-args", "-r", "__node:=other", "--params-file", "/tmp/p.yaml", "-r", "__ns:=/robot",
            "--remap", "mp4_driver:__node:=x", "-r", "joint_states:=js", "__name:=legacy"]
    assert sp.child_ros_args(argv) == ["--ros-args", "--params-file", "/tmp/p.yaml", "-r", "__ns:=/robot",
                                       "-r", "joint_states:=js"]
    assert sp.child_ros_args(["driver"]) == []


def _sink(monkeypatch, code):
    real = subprocess.Popen
    monkeypatch.setattr(sp.subprocess, "Popen", lambda cmd, **kw: real([sys.executable, "-c", code], **kw))
    log = []
    return sp.ChildSink(dc.JOINT_NAMES, argv=["driver"], out=log.append), log


def test_sending_never_waits_for_a_child_that_does_not_read(monkeypatch):
    sink, log = _sink(monkeypatch, "import sys, time; time.sleep(1.0); sys.stdin.buffer.read()")
    frame = sp.pack(_state(), with_imu=True)
    t0 = time.monotonic()
    for _ in range(2000):                                       # 10 s of frames, far more than the pipe holds
        sink.send(frame)
    assert time.monotonic() - t0 < 0.5
    assert sink.dropped > 0 and len(log) == 1 and "dropped" in log[0]
    sink.close()
    assert sink.proc.returncode == 0                            # it read to the end of its input and exited


def test_a_child_that_has_ended_is_reported_once(monkeypatch):
    sink, log = _sink(monkeypatch, "pass")
    sink.proc.wait(5.0)
    frame = sp.pack(_state(), with_imu=False)
    for _ in range(5):
        sink.send(frame)
    assert len(log) == 1 and "ended" in log[0]
    sink.close()
