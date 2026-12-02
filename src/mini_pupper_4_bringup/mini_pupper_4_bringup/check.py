# SPDX-License-Identifier: Apache-2.0
"""Check one layer of the stack: prints PASS or FAIL with a hint. Nothing is moved.

    ros2 run mini_pupper_4_bringup check sim          # or robot, description, perception, locomotion, odometry, slam, navigation
"""
import sys
import time

import rclpy
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory

from .mode import use_sim_time

LISTEN_S = 3.0
FRAME_S = 10.0
# layer -> (topic, type, minimum rate in Hz, hint)
TOPICS = {
    "sim": [("/clock", Clock, 100, "the simulator isn't running: start sim.launch.py"),
            ("/joint_states", JointState, 150, "no joint angles from the simulator"),
            ("/imu/data", Imu, 80, "no IMU from the simulator"),
            ("/scan_raw", LaserScan, 8, "no lidar scan from the simulator")],
    "robot": [("/joint_states", JointState, 150, "no joint angles: is the robot driver running and the servo board on?"),
              ("/imu/data", Imu, 80, "no IMU from the robot driver"),
              ("/scan_raw", LaserScan, 8, "no lidar scan: is the lidar node running?")],
    "perception": [("/scan", LaserScan, 8, "no levelled scan: start perception.launch.py (it needs /scan_raw and /imu/data)")],
    "locomotion": [("/joint_trajectory_controller/joint_trajectory", JointTrajectory, 20,
                    "the gait sends no joint targets: start locomotion.launch.py")],
    "odometry": [("/odom", Odometry, 30, "no fused odometry: start odometry.launch.py with the same gait as locomotion")],
}
FRAMES = {
    "description": [("base_link", "lidar_link"), ("base_link", "imu_link")],
    "odometry": [("odom", "base_link")],
    "slam": [("map", "odom")],
}
NAV_NODES = ["controller_server", "planner_server", "bt_navigator", "velocity_smoother", "collision_monitor"]


class Check(Node):
    def __init__(self):
        super().__init__("stack_check", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=use_sim_time())])
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def rates(self, topics):
        counts = {t: 0 for t, *_ in topics}
        subs = [self.create_subscription(typ, t, lambda _m, t=t: counts.__setitem__(t, counts[t] + 1), 50)
                for t, typ, *_ in topics]
        # Count only once messages arrive: finding the publishers can take seconds on a busy machine.
        end = time.monotonic() + LISTEN_S
        while time.monotonic() < end and not all(counts.values()):
            rclpy.spin_once(self, timeout_sec=0.05)
        for t in counts:
            counts[t] = 0
        sim = []                       # simulated time from /clock, so a slow laptop still passes
        clock = (self.create_subscription(Clock, "/clock", lambda m: sim.append(m.clock.sec + m.clock.nanosec * 1e-9), 50)
                 if use_sim_time() else None)
        t0 = time.monotonic()
        self.spin_for(LISTEN_S)
        elapsed = sim[-1] - sim[0] if len(sim) > 1 else time.monotonic() - t0
        for s in subs:
            self.destroy_subscription(s)
        if clock:
            self.destroy_subscription(clock)
        return {t: counts[t] / max(elapsed, 1e-3) for t in counts}

    def frame(self, parent, child):
        # A new node first has to find the transform publishers: on a busy machine that alone can take more than 3 s.
        # A frame that exists passes as soon as it arrives, so the longer wait costs time only when a frame is missing.
        end = time.monotonic() + FRAME_S
        while time.monotonic() < end:
            if self.tf.can_transform(parent, child, Time()):
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return False

    def map_received(self):
        got = []
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        s = self.create_subscription(OccupancyGrid, "/map", lambda m: got.append(m), qos)
        self.spin_for(LISTEN_S + 2.0)
        self.destroy_subscription(s)
        return got[-1] if got else None

    def active(self, node):
        cli = self.create_client(GetState, f"/{node}/get_state")
        if not cli.wait_for_service(timeout_sec=LISTEN_S + 2.0):     # discovery can take seconds on a busy machine
            return "not running"
        fut = cli.call_async(GetState.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)
        return fut.result().current_state.label if fut.result() else "no answer"


def main():
    layers = ["sim", "robot", "description", "perception", "locomotion", "odometry", "slam", "navigation"]
    if len(sys.argv) < 2 or sys.argv[1] not in layers:
        print("usage: ros2 run mini_pupper_4_bringup check " + "|".join(layers))
        return 2
    layer = sys.argv[1]
    rclpy.init()
    n = Check()
    results = []
    for topic, _typ, minimum, hint in TOPICS.get(layer, []):
        hz = n.rates([(topic, _typ)])[topic]
        results.append((hz >= minimum, f"{topic} at {hz:.0f} Hz (needs {minimum})", hint))
    for parent, child in FRAMES.get(layer, []):
        ok = n.frame(parent, child)
        hint = {"description": "start description.launch.py", "odometry": "the EKF publishes no odom -> base_link",
                "slam": "slam_toolbox hasn't placed the robot on a map yet (it needs /scan and odom -> base_link)"}[layer]
        results.append((ok, f"frame {parent} -> {child}", hint))
    if layer == "slam":
        m = n.map_received()
        results.append((m is not None, "a map on /map" + (f" ({m.info.width} x {m.info.height} cells)" if m else ""),
                        "no map yet: is slam.launch.py running, with /scan arriving?"))
    if layer == "navigation":
        for node in NAV_NODES:
            st = n.active(node)
            results.append((st == "active", f"{node} {st}", "Nav2 is still starting (wait 20 s) or needs the map and odometry"))
    bad = 0
    for ok, what, hint in results:
        print(("PASS  " if ok else "FAIL  ") + what + ("" if ok else f"\n      hint: {hint}"))
        bad += not ok
    print(f"{layer}: {'PASS' if not bad else 'FAIL'}")
    n.destroy_node()
    rclpy.try_shutdown()
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
