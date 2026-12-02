# SPDX-License-Identifier: Apache-2.0
"""ROS 2 node: the RL walker as a locomotion node, with the same interface as the Stanford controller, and the RL
get-up: after a fall the get-up policy takes over until the robot stands, then the walker again.

Subscribes  /cmd_vel (geometry_msgs/Twist), /joint_states (200 Hz), /imu/data (orientation, gyro, accelerometer)
Publishes   /joint_trajectory_controller/joint_trajectory (trajectory_msgs/JointTrajectory, one point, 50 Hz),
            /locomotion/state (std_msgs/String: standing, walking, fallen, getting_up)
Commands are clipped to the walker's trained range: 0.12 m/s forward and back, 0.08 m/s sideways, 0.6 rad/s.
A non-finite command is replaced by zero. With no command for ``command_timeout`` seconds the command is zero and the
walker stands and balances.
Falls and get-ups follow the robot runner's rules (``getup.Locomotion``). While the robot is fallen or getting up,
cmd_vel is ignored. "fallen" means lying (tilted over 60 degrees during a get-up) or given up (``getup_timeout``
seconds in one get-up, or a fall after ``getup_max`` get-ups); after giving up the node sends nothing more and the
robot holds its last targets. ``getup_max`` 0: the first fall ends walking.
"""
import math
import os
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .getup import Locomotion, WALK
from .walker import Walker, shape_turn

JOINT_NAMES = [f"{leg}_{j}" for leg in ("front_right", "front_left", "back_right", "back_left")
               for j in ("hip_joint", "leg_upper_joint", "leg_lower_joint")]


def quat_to_up_in_body(w, x, y, z):
    """The world's z axis seen from the body (the third row of the body-to-world rotation)."""
    return np.array([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)])


class WalkerNode(Node):
    def __init__(self):
        super().__init__("rl_walker")
        share = Path(get_package_share_directory("mini_pupper_4_policies")) / "policies"
        self.declare_parameter("policy_dir", str(share / "walker"))
        self.declare_parameter("getup_policy_dir", str(share / "getup"))
        self.declare_parameter("getup_timeout", 20.0)
        self.declare_parameter("getup_max", 10)
        self.declare_parameter("getup_phase_restart", 1.0)
        self.declare_parameter("command_timeout", 0.5)
        # On the robot a turn on the spot at 0.6 rad/s right after walking forward often does not start (the policy
        # stands still). turn_wz (rad/s): a turn on the spot is sent at least this fast (up to 1.2); 0: as commanded.
        # turn_creep (m/s): a slight forward speed added to a turn on the spot; 0: off.
        self.declare_parameter("turn_wz", 0.0)
        self.declare_parameter("turn_creep", 0.0)
        self.declare_parameter("trajectory_topic", "/joint_trajectory_controller/joint_trajectory")
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.loco = Locomotion(gp("policy_dir"), gp("getup_policy_dir"), timeout_s=float(gp("getup_timeout")),
                               max_getups=int(gp("getup_max")), phase_restart_s=float(gp("getup_phase_restart")),
                               log=lambda s: self.get_logger().info(s))
        self.walker = self.loco.walker
        self.timeout = float(self.get_parameter("command_timeout").value)
        self.turn_creep = float(self.get_parameter("turn_creep").value)
        self.turn_wz = float(self.get_parameter("turn_wz").value)
        self.cmd = np.zeros(3)
        self.spin = False
        self.cmd_time = None
        self.gyro = None
        self.up = None
        self.last_state = None
        self.index = None
        self.pub = self.create_publisher(JointTrajectory, self.get_parameter("trajectory_topic").value, 10)
        self.pub_state = self.create_publisher(String, "locomotion/state", 10)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.create_subscription(JointState, "joint_states", self.on_joints, 50)
        self.create_subscription(Imu, "imu/data", self.on_imu, 20)
        self.timer = self.create_timer(0.02, self.tick)
        if self.turn_wz:
            self.get_logger().info(f"turn on the spot at {self.turn_wz:g} rad/s or faster")
        if self.turn_creep:
            self.get_logger().info(f"turn creep {self.turn_creep:g} m/s added to pure turn commands")
        self.get_logger().info(f"RL walker ready: {self.get_parameter('policy_dir').value}; send geometry_msgs/Twist "
                               "to cmd_vel (limits 0.12 m/s, 0.08 m/s sideways, 0.6 rad/s; 1.2 rad/s on the spot)")

    def on_cmd(self, msg: Twist):
        if self.loco.mode != WALK:          # fallen or getting up: commands are ignored
            return
        vals = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not all(math.isfinite(v) for v in vals):
            self.cmd[:] = 0
            return
        self.cmd[:] = shape_turn(vals, self.turn_wz, self.turn_creep)
        self.spin = Walker.is_spin(vals)        # decided before the creep, so the creep keeps the faster turn
        self.cmd_time = self.get_clock().now()

    def on_joints(self, msg: JointState):
        if self.index is None:
            try:
                self.index = [list(msg.name).index(n) for n in JOINT_NAMES]
            except ValueError:
                return
        self.walker.push_joints(np.asarray(msg.position)[self.index])

    def on_imu(self, msg: Imu):
        o = msg.orientation
        self.up = quat_to_up_in_body(o.w, o.x, o.y, o.z)
        a = msg.angular_velocity
        self.gyro = np.array([a.x, a.y, a.z])
        acc = msg.linear_acceleration
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.loco.push_imu(self.gyro, (acc.x, acc.y, acc.z), t)

    def tick(self):
        if self.gyro is None or self.walker.latest is None:
            return
        now = self.get_clock().now()
        if self.loco.mode != WALK or self.cmd_time is None or now - self.cmd_time > Duration(seconds=self.timeout):
            self.cmd[:] = 0
        q = self.loco.step(self.gyro, -self.up, self.cmd, now.nanoseconds * 1e-9, spin=self.spin)
        state = self.loco.state()
        self.pub_state.publish(String(data=state))
        if state != self.last_state:
            self.get_logger().info(f"locomotion state: {state}")
            self.last_state = state
        if q is None:                       # given up: hold
            return
        msg = JointTrajectory()
        msg.header.stamp = now.to_msg()
        msg.joint_names = JOINT_NAMES
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q]
        pt.time_from_start = Duration(seconds=0.02).to_msg()
        msg.points = [pt]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = WalkerNode()
    prio = int(node.declare_parameter("rt_priority", 0).value)     # on the robot: the policy must keep its 50 Hz
    if prio > 0:
        try:
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(prio))
            node.get_logger().info(f"real-time priority {prio} (SCHED_FIFO)")
        except (PermissionError, OSError) as exc:
            node.get_logger().warn(f"NO real-time priority ({exc}): set an rtprio limit for this user and log in again")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
