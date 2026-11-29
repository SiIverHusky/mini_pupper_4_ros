# SPDX-License-Identifier: Apache-2.0
"""driver_node.py's wiring with STUB rclpy and message modules (no ROS here): parameters, topics, rates, the callbacks
into the core. It does not test rclpy, DDS, QoS or real message types."""
import sys
import time
import types
from types import SimpleNamespace

import numpy as np
from conftest import C

from mini_pupper_4_driver import core as dc


class _Msg:
    def __init__(self, **kw):
        self.__dict__.update(kw)


def _vec():
    return SimpleNamespace(x=0.0, y=0.0, z=0.0)


class JointState(_Msg):
    def __init__(self):
        self.header = SimpleNamespace(stamp=None, frame_id="")
        self.name, self.position, self.velocity = [], [], []


class Imu(_Msg):
    def __init__(self):
        self.header = SimpleNamespace(stamp=None, frame_id="")
        self.orientation = SimpleNamespace(w=1.0, x=0.0, y=0.0, z=0.0)
        self.angular_velocity, self.linear_acceleration = _vec(), _vec()


class Node:
    def __init__(self, name):
        self.name, self.pubs, self.subs, self.srvs, self.params = name, {}, {}, {}, {}

    def declare_parameters(self, ns, items):
        over = STUB.overrides
        return [SimpleNamespace(name=n, value=over.get(n, v)) for n, v in items]

    def create_publisher(self, typ, topic, depth):
        pub = SimpleNamespace(msgs=[], publish=None)
        pub.publish = pub.msgs.append
        self.pubs[topic] = pub
        return pub

    def create_subscription(self, typ, topic, cb, depth):
        self.subs[topic] = cb

    def create_service(self, typ, name, cb):
        self.srvs[name] = cb

    def get_logger(self):
        return SimpleNamespace(info=STUB.log.append, warn=STUB.log.append, error=STUB.log.append)

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=time.time_ns()))

    def destroy_node(self):
        pass


class Time:
    def __init__(self, nanoseconds):
        self.ns = nanoseconds

    def to_msg(self):
        return self.ns


STUB = SimpleNamespace(overrides={}, log=[], ok=True)


def install_stubs(monkeypatch):
    mods = {
        "rclpy": types.ModuleType("rclpy"), "rclpy.node": types.ModuleType("rclpy.node"),
        "rclpy.time": types.ModuleType("rclpy.time"), "rclpy.executors": types.ModuleType("rclpy.executors"),
        "sensor_msgs": types.ModuleType("sensor_msgs"), "sensor_msgs.msg": types.ModuleType("sensor_msgs.msg"),
        "std_msgs": types.ModuleType("std_msgs"), "std_msgs.msg": types.ModuleType("std_msgs.msg"),
        "std_srvs": types.ModuleType("std_srvs"), "std_srvs.srv": types.ModuleType("std_srvs.srv"),
        "trajectory_msgs": types.ModuleType("trajectory_msgs"), "trajectory_msgs.msg": types.ModuleType("trajectory_msgs.msg"),
    }
    mods["rclpy"].ok = lambda: STUB.ok
    mods["rclpy.node"].Node = Node
    mods["rclpy.time"].Time = Time
    mods["rclpy.executors"].ExternalShutdownException = type("ExternalShutdownException", (Exception,), {})
    mods["sensor_msgs.msg"].JointState, mods["sensor_msgs.msg"].Imu = JointState, Imu
    mods["std_msgs.msg"].Bool = mods["std_msgs.msg"].String = _Msg
    mods["std_srvs.srv"].Trigger = _Msg
    mods["trajectory_msgs.msg"].JointTrajectory = _Msg
    for name, mod in mods.items():
        monkeypatch.setitem(sys.modules, name, mod)
    monkeypatch.delitem(sys.modules, "mini_pupper_4_driver.driver_node", raising=False)
    import mini_pupper_4_driver.driver_node as driver_node
    return driver_node


def make_node(monkeypatch, robot, **params):
    dn = install_stubs(monkeypatch)
    STUB.overrides = {"port": robot.port, **params}
    STUB.log, STUB.ok = [], True
    monkeypatch.setattr(dc.Contract, "load", classmethod(lambda cls, *a, **k: C))
    node = dn.DriverNode()
    return node


def stop_node(node):
    STUB.ok = False
    node.thread.join(1.0)
    if node.core.streaming:
        node.core.estop()
    node.core.close()


def test_node_publish_only_topics_and_rates(robot, monkeypatch):
    node = make_node(monkeypatch, robot)
    try:
        assert set(node.pubs) == {"joint_states", "imu/data"}
        assert set(node.subs) == {"/joint_trajectory_controller/joint_trajectory", "/locomotion/state", "/estop"}
        assert set(node.srvs) == {"~/stop"} and node.publish_only is True
        time.sleep(1.6)                               # 1 s gyro bias, then IMU messages
        js, imu = node.pubs["joint_states"].msgs, node.pubs["imu/data"].msgs
        n_js = len(js)
        time.sleep(1.0)
        rate_js = len(js) - n_js
        assert 150 <= rate_js <= 205, rate_js
        assert js[-1].name == dc.JOINT_NAMES and len(js[-1].position) == 12 and len(js[-1].velocity) == 12
        assert imu and imu[-1].header.frame_id == "imu_link" and abs(imu[-1].linear_acceleration.z - 9.80665) < 0.02
        assert abs(js[-1].header.stamp - time.time_ns()) < 0.1e9
        assert robot.frames == [] and not robot.armed_seen
    finally:
        stop_node(node)


def test_node_drives_the_core(robot, monkeypatch):
    node = make_node(monkeypatch, robot, publish_only=False)
    try:
        end = time.monotonic() + 5.0
        while not node.core.streaming and time.monotonic() < end:
            time.sleep(0.01)
        assert node.core.streaming
        q = np.asarray(C.stand_joint_rad) + 0.05
        traj = _Msg(joint_names=list(dc.JOINT_NAMES), points=[_Msg(positions=list(q))])
        for _ in range(20):
            node.subs["/joint_trajectory_controller/joint_trajectory"](traj)
            node.subs["/locomotion/state"](_Msg(data="walking"))
            time.sleep(0.01)
        assert np.array_equal(node.core.targets(), q)
        assert robot.frames[-1][0] == dc.JointMap(C).dd_from_joint(q).astype(int).tolist()
        node.subs["/estop"](_Msg(data=True))
        time.sleep(0.05)
        assert not node.core.streaming and not robot.armed
    finally:
        stop_node(node)
