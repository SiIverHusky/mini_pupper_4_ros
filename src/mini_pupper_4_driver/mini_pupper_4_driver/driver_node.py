# SPDX-License-Identifier: Apache-2.0
"""ROS 2 node: the Mini Pupper 4 SKU2 seen from ROS like the MuJoCo bridge (bridge_node.py), over ``core``.

Publishes
  /joint_states             sensor_msgs/JointState   every STATE frame (200 Hz), JOINT_NAMES order, URDF radians, rad/s
  /imu/data                 sensor_msgs/Imu          every second frame (100 Hz), frame imu_link: orientation (roll, pitch
                            from the runner's GravityFilter, yaw gyro-integrated: the bridge's imu_attitude:=filter maths),
                            gyro rad/s (bias removed), accelerometer m/s^2 (body frame, +g up)
Subscribes
  /joint_trajectory_controller/joint_trajectory  trajectory_msgs/JointTrajectory: the first point, by joint name
  /locomotion/state         std_msgs/String: getting_up or fallen turns the firmware's get-up mode on
  /estop                    std_msgs/Bool: true = limp now
Service
  ~/stop                    std_srvs/Trigger: graceful stop (ramp to the stand, hold, disarm; in a get-up, limp)
Parameters
  port (/dev/ttyAMA0), baud (921600), publish_only (true: never arms, never sends SET_ALL), contract ("" = mp4_sim's
  SKU2 contract), getup ("auto": probe the firmware; "off"), clear (false: refuse a latched fault)
Stamps: the wall clock (no /clock, no use_sim_time), each frame's host receipt time.
"""
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory

from . import core as dc


class DriverNode(Node):
    def __init__(self):
        super().__init__("mp4_driver")
        g = {x.name: x.value for x in self.declare_parameters("", [
            ("port", "/dev/ttyAMA0"), ("baud", 921600), ("publish_only", True), ("contract", ""), ("getup", "auto"),
            ("clear", False)])}
        contract = dc.Contract.load(g["contract"]) if g["contract"] else None
        self.publish_only = bool(g["publish_only"])
        self.core = dc.DriverCore(g["port"], int(g["baud"]), contract=contract, getup=g["getup"], clear=bool(g["clear"]),
                                  out=lambda s: self.get_logger().info(s))
        self.pub_js = self.create_publisher(JointState, "joint_states", 10)
        self.pub_imu = self.create_publisher(Imu, "imu/data", 10)
        self.create_subscription(JointTrajectory, "/joint_trajectory_controller/joint_trajectory", self.on_traj, 10)
        self.create_subscription(String, "/locomotion/state", self.on_state, 10)
        self.create_subscription(Bool, "/estop", self.on_estop, 10)
        self.create_service(Trigger, "~/stop", self.on_stop)
        self.core.open()
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()
        threading.Thread(target=self.bring_up, daemon=True).start()

    def bring_up(self):
        try:
            self.core.start(publish_only=self.publish_only)
            self.get_logger().info(f"driver up: {self.core.status()}")
        except dc.Refused as exc:
            self.get_logger().error(f"not armed: {exc} (publishing only)")

    # ---- inputs
    def on_traj(self, msg: JointTrajectory):
        if msg.points:
            self.core.set_targets(list(msg.joint_names), list(msg.points[0].positions))

    def on_state(self, msg: String):
        self.core.set_locomotion_state(msg.data)

    def on_estop(self, msg: Bool):
        if msg.data:
            self.core.estop()
            self.get_logger().warn("e-stop")

    def on_stop(self, _req, res):
        res.message = self.core.stop(wait=True) or "not streaming"
        res.success = True
        return res

    # ---- outputs
    def stamp(self, t_mono: float):
        ns = self.get_clock().now().nanoseconds - int(round((time.monotonic() - t_mono) * 1e9))
        return Time(nanoseconds=ns).to_msg()

    def loop(self):
        tick = None
        while rclpy.ok():
            st = self.core.wait_state(after_tick=tick, timeout=0.1)
            if st is None:
                continue
            tick = st.tick
            js = JointState()
            js.header.stamp = self.stamp(st.stamp)
            js.name = dc.JOINT_NAMES
            js.position = [float(v) for v in st.position]
            js.velocity = [float(v) for v in st.velocity]
            self.pub_js.publish(js)
            if tick % 2 == 0 and st.imu_ok:
                m = Imu()
                m.header.stamp, m.header.frame_id = self.stamp(st.imu_stamp), "imu_link"
                m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z = (float(v) for v in st.orientation)
                m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (float(v) for v in st.gyro)
                m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = (float(v) for v in st.accel)
                self.pub_imu.publish(m)


def main():
    rclpy.init()
    node = DriverNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.core.streaming:
            node.core.estop()              # Ctrl-C or shutdown: limp, as the runner's Ctrl-C
        node.core.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
