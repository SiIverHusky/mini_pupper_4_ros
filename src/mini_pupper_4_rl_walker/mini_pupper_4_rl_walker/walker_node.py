# SPDX-License-Identifier: Apache-2.0
"""ROS 2 node: the RL walker as a locomotion node, with the same interface as the Stanford controller.

Subscribes  /cmd_vel (geometry_msgs/Twist), /joint_states (200 Hz), /imu/data (orientation and gyro)
Publishes   /joint_trajectory_controller/joint_trajectory (trajectory_msgs/JointTrajectory, one point, 50 Hz),
            /locomotion/state (std_msgs/String: standing, walking, fallen)
Commands are clipped to the walker's trained range: 0.12 m/s forward and back, 0.08 m/s sideways, 0.6 rad/s.
A non-finite command is replaced by zero. With no command for ``command_timeout`` seconds the command is zero and the
walker stands and balances. Tilted more than 60 degrees, the node sends the stand pose instead of the policy's targets.
"""
import math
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

from .walker import Walker

JOINT_NAMES = [f"{leg}_{j}" for leg in ("front_right", "front_left", "back_right", "back_left")
               for j in ("hip_joint", "leg_upper_joint", "leg_lower_joint")]


def quat_to_up_in_body(w, x, y, z):
    """The world's z axis seen from the body (the third row of the body-to-world rotation)."""
    return np.array([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)])


class WalkerNode(Node):
    def __init__(self):
        super().__init__("rl_walker")
        default = str(Path(get_package_share_directory("mini_pupper_4_policies")) / "policies" / "walker")
        self.declare_parameter("policy_dir", default)
        self.declare_parameter("command_timeout", 0.5)
        self.declare_parameter("trajectory_topic", "/joint_trajectory_controller/joint_trajectory")
        self.walker = Walker(self.get_parameter("policy_dir").value)
        self.timeout = float(self.get_parameter("command_timeout").value)
        self.cmd = np.zeros(3)
        self.cmd_time = None
        self.gyro = None
        self.up = None
        self.index = None
        self.pub = self.create_publisher(JointTrajectory, self.get_parameter("trajectory_topic").value, 10)
        self.pub_state = self.create_publisher(String, "locomotion/state", 10)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.create_subscription(JointState, "joint_states", self.on_joints, 50)
        self.create_subscription(Imu, "imu/data", self.on_imu, 20)
        self.timer = self.create_timer(0.02, self.tick)
        self.get_logger().info(f"RL walker ready: {self.get_parameter('policy_dir').value}; send geometry_msgs/Twist "
                               "to cmd_vel (limits 0.12 m/s, 0.08 m/s sideways, 0.6 rad/s)")

    def on_cmd(self, msg: Twist):
        vals = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not all(math.isfinite(v) for v in vals):
            self.cmd[:] = 0
            return
        self.cmd[:] = vals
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

    def tick(self):
        if self.gyro is None or self.walker.latest is None:
            return
        now = self.get_clock().now()
        if self.cmd_time is None or now - self.cmd_time > Duration(seconds=self.timeout):
            self.cmd[:] = 0
        fallen = self.up[2] < math.cos(math.radians(60))
        q = self.walker.stand_targets() if fallen else self.walker.step(self.gyro, -self.up, self.cmd)
        msg = JointTrajectory()
        msg.header.stamp = now.to_msg()
        msg.joint_names = JOINT_NAMES
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q]
        pt.time_from_start = Duration(seconds=0.02).to_msg()
        msg.points = [pt]
        self.pub.publish(msg)
        state = "fallen" if fallen else ("walking" if np.abs(self.cmd).max() > 1e-3 else "standing")
        self.pub_state.publish(String(data=state))


def main():
    rclpy.init()
    node = WalkerNode()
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
