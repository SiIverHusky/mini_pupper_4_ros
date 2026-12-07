# SPDX-License-Identifier: Apache-2.0
"""ROS 2 node: the Mini Pupper 4 SKU2 seen from ROS like the MuJoCo bridge (bridge_node.py), over ``core``.

Publishes (from a child process, node mp4_driver_state: see state_publisher.py)
  /joint_states             sensor_msgs/JointState   every STATE frame (200 Hz), JOINT_NAMES order, URDF radians, rad/s
  /imu/data                 sensor_msgs/Imu          every second frame (100 Hz), frame imu_link: orientation (roll, pitch
                            from the runner's GravityFilter, yaw gyro-integrated: the bridge's imu_attitude:=filter maths),
                            gyro rad/s (bias removed), accelerometer m/s^2 (body frame, +g up)
Subscribes
  /joint_trajectory_controller/joint_trajectory  trajectory_msgs/JointTrajectory: the first point, by joint name
  /locomotion/state         std_msgs/String: getting_up or fallen turns the firmware's get-up mode on
  /estop                    std_msgs/Bool: true = limp now
Services
  ~/stop                    std_srvs/Trigger: graceful stop (ramp to the stand, hold, disarm; in a get-up, limp)
  ~/release                 std_srvs/Trigger: session-style firmware: stop the keepalive, so the board takes the robot
                            back and stands it up by itself about 2 s later
  ~/arm                     std_srvs/Trigger, only with arm_on_request: arm a driver started publish-only. It answers at
                            once; the log says "driver up" or "not armed"
Parameters
  port (/dev/ttyAMA0), baud (921600), publish_only (true: never arms; on a session-style firmware only the disarmed
  keepalive frame is sent), contract ("": the walker's or mp4_sim's SKU2 contract), walker_policy_dir ("": if set and
  contract is empty, <walker_policy_dir>/sku2_contract.json; if both are set their sha256 must agree, else the node does
  not start), getup ("auto": probe the firmware; "off"), clear (false: a latched current or temperature fault is
  cleared only once the servos have cooled, a board fault never), arm_on_request (false; true: start publish-only and
  offer ~/arm), rt_priority (0: none; 1-99: SCHED_FIFO for the driver's link, state and control threads; needs an rtprio
  limit or CAP_SYS_NICE, else a warning), temp_limp_c (80: any servo above it for 1 s, armed or holding: limp; 0: off),
  servo_mode ("pwm": the gains the policies were identified with; "current": the servo boards' current loop with the
  board firmware's walking preset), estop_file ("": off; a path: limp as soon as that file exists, an e-stop that needs
  no ROS discovery)
/estop is taken by a second node (mp4_driver_estop) spun by its own executor thread, so it acts while ~/stop is still
running. (A multi-threaded executor would do the same, but its polling starves the driver's own threads: the stand ramp
then misses the board's 100 ms watchdog.)
Stamps: the wall clock (no /clock, no use_sim_time), each frame's host receipt time.
"""
import os
import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory

from . import core as dc
from . import state_publisher as sp


class DriverNode(Node):
    def __init__(self, publish_in_process: bool = False):
        """``publish_in_process``: publish /joint_states and /imu/data from this process (tests without ROS); the
        default is the child process (state_publisher.py)."""
        super().__init__("mp4_driver")
        g = {x.name: x.value for x in self.declare_parameters("", [
            ("port", "/dev/ttyAMA0"), ("baud", 921600), ("publish_only", True), ("contract", ""),
            ("walker_policy_dir", ""), ("getup", "auto"), ("clear", False), ("arm_on_request", False),
            ("rt_priority", 0), ("temp_limp_c", 80.0), ("servo_mode", "pwm"), ("estop_file", "")])}
        path, sha = dc.resolve_contract(g["contract"], g["walker_policy_dir"])     # Refused: the node does not start
        self.get_logger().info(f"contract {path} sha256 {sha}")
        contract = dc.Contract.load(path)
        self.arm_on_request = bool(g["arm_on_request"])
        self.publish_only = bool(g["publish_only"]) or self.arm_on_request
        self.core = dc.DriverCore(g["port"], int(g["baud"]), contract=contract, getup=g["getup"], clear=bool(g["clear"]),
                                  out=lambda s: self.get_logger().info(s), temp_limp_c=float(g["temp_limp_c"]),
                                  servo_mode=str(g["servo_mode"]))
        if publish_in_process:
            self.sink = sp.InProcessSink(self, dc.JOINT_NAMES, JointState, Imu, Time)
        else:
            self.sink = sp.ChildSink(dc.JOINT_NAMES, out=lambda s: self.get_logger().warn(s))
        self.create_subscription(JointTrajectory, "/joint_trajectory_controller/joint_trajectory", self.on_traj, 10)
        self.create_subscription(String, "/locomotion/state", self.on_state, 10)
        self.create_service(Trigger, "~/stop", self.on_stop)
        self.create_service(Trigger, "~/release", self.on_release)
        if self.arm_on_request:
            self.create_service(Trigger, "~/arm", self.on_arm)
        self._arming = False
        self.create_timer(30.0, self.report_servos)
        self.estop_node = Node("mp4_driver_estop")                  # its own executor: never queued behind ~/stop
        self.estop_node.create_subscription(Bool, "/estop", self.on_estop, 10)
        self.set_priority(int(g["rt_priority"]))       # after the publisher's child process, before the driver's threads
        self.core.open()
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()
        threading.Thread(target=self.bring_up, daemon=True).start()
        self.estop_file = str(g["estop_file"])
        if self.estop_file:
            threading.Thread(target=self.watch_estop_file, name="estop-file", daemon=True).start()

    def watch_estop_file(self):
        """An e-stop that needs no ROS discovery: the start script creates the file (a fresh rclpy process can take
        seconds to find /estop on a busy computer)."""
        while not os.path.exists(self.estop_file):
            time.sleep(0.05)
        self.core.estop()
        self.get_logger().warn(f"e-stop (file {self.estop_file})")

    def bring_up(self):
        try:
            self.core.start(publish_only=self.publish_only)
            if self.core.link_error:        # no answer from the servo board: nothing to wait for
                self.get_logger().error(f"bring-up failed: the servo board does not answer ({self.core.link_error})")
                return
            self.get_logger().info(("sensors up (not armed): " if self.publish_only else "driver up: ")
                                   + f"{self.core.status()}")
        except dc.Refused as exc:
            self.get_logger().error(f"not armed: {exc} (publishing only)")
        except Exception as exc:     # noqa: BLE001 - reported, the node keeps publishing what it reads
            self.get_logger().error(f"bring-up failed: {type(exc).__name__}: {exc}")

    def set_priority(self, prio: int):
        """SCHED_FIFO for this thread and the threads it starts from here on (the link's reader, the state, control and
        keepalive threads): a busy computer must not make the driver miss the board's 100 ms watchdog."""
        if prio <= 0:
            return
        try:
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(prio))
            self.get_logger().info(f"real-time priority {prio} (SCHED_FIFO)")
        except (PermissionError, OSError) as exc:
            self.get_logger().warn(f"NO real-time priority ({exc}): on a busy computer the board's watchdog can trip. "
                                   "Set an rtprio limit for this user (see the install step) and log in again")

    def arm_thread(self):
        try:
            self.core.arm_request()
            self.get_logger().info(f"driver up: {self.core.status()}")
        except dc.Refused as exc:
            self.get_logger().error(f"not armed: {exc} (publishing only)")
        except Exception as exc:     # noqa: BLE001
            self.get_logger().error(f"arming failed: {type(exc).__name__}: {exc}")
        finally:
            self._arming = False

    def on_arm(self, _req, res):
        if self.core.streaming or self._arming:
            res.success, res.message = True, "armed already" if self.core.streaming else "arming"
            return res
        self._arming = True
        threading.Thread(target=self.arm_thread, name="driver-arm", daemon=True).start()
        res.success, res.message = True, "arming: the robot stands; watch the log for 'driver up'"
        return res

    def report_servos(self):
        s = self.core.status()
        self.get_logger().info(f"servos: hottest now {s['temp_now_c']} degC, highest {s['temp_max_c']} degC (servo "
                               f"{s['temp_max_servo']}), largest current {s['cur_max_ma']} mA; streaming {s['streaming']}")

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

    def on_release(self, _req, res):
        res.message = self.core.release()
        res.success = res.message.startswith("released")
        if res.success:
            self.get_logger().warn(res.message)
        return res

    # ---- outputs
    def loop(self):
        """Every STATE frame to the publisher (the IMU every second one): no rclpy call here, so a middleware stall
        cannot hold this process (see state_publisher.py)."""
        tick = None
        while rclpy.ok():
            st = self.core.wait_state(after_tick=tick, timeout=0.1)
            if st is None:
                continue
            tick = st.tick
            self.sink.send(sp.pack(st, with_imu=tick % 2 == 0 and st.imu_ok))


def _spin(executor):
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


def main():
    rclpy.init()
    try:
        node = DriverNode()
    except dc.Refused as exc:
        print(f"[mp4_driver] not started: {exc}", file=sys.stderr, flush=True)
        rclpy.shutdown()
        sys.exit(1)
    executor, estop_executor = SingleThreadedExecutor(), SingleThreadedExecutor()
    executor.add_node(node)
    estop_executor.add_node(node.estop_node)
    threading.Thread(target=_spin, args=(estop_executor,), name="estop-executor", daemon=True).start()
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.core.streaming:
            node.core.estop()              # Ctrl-C or shutdown: limp, as the runner's Ctrl-C
        node.core.close()                  # session style: logs that the board stands the robot up by itself
        node.sink.close()
        estop_executor.shutdown()
        executor.shutdown()
        node.estop_node.destroy_node()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
