# SPDX-License-Identifier: Apache-2.0
"""Leg odometry from the walking command, the way the real robot can have it.

The gaits are open loop: they step at the speed they are told. So the speed the robot makes is estimated from the command the
gait executes (clipped and timed out as the gait does), times a measured scale per gait, and published as `odom/raw`.
The heading comes from the gyro: `imu/gyro` carries its yaw rate, set to zero while the body is tipped over, when a
2D estimate's yaw would be meaningless. An EKF (robot_localization) fuses the two into `/odom` and `odom` -> `base_link`.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import String

# What each gait does with /cmd_vel: limits (vx, vy, wz) and the time after which an old command counts as zero.
GAITS = {
    "rl": {"limits": (0.12, 0.08, 0.6), "timeout": 0.5},        # mini_pupper_4_rl_walker walker.py, walker_node.py
    "stanford": {"limits": (0.2, 0.2, 2.0), "timeout": 0.5},    # mini_pupper_4_control stanford_gait_controller.cpp, stanford_node.cpp
}


class LegOdometry(Node):
    def __init__(self):
        super().__init__("leg_odometry")
        gait = self.declare_parameter("gait", "rl").value
        self.limits = GAITS[gait]["limits"]
        self.timeout = GAITS[gait]["timeout"]
        self.scale_x = float(self.declare_parameter("scale_x", 1.0).value)
        self.scale_y = float(self.declare_parameter("scale_y", 1.0).value)
        self.max_tilt = math.radians(float(self.declare_parameter("max_tilt_deg", 30.0).value))
        self.var_v = float(self.declare_parameter("speed_variance", 0.0004).value)
        self.cmd = (0.0, 0.0)
        self.cmd_t = None
        self.state = "walking" if gait != "rl" else "standing"   # only the RL walker reports its state
        self.state_gated = gait == "rl"
        self.pub_odom = self.create_publisher(Odometry, "odom/raw", 10)
        self.pub_gyro = self.create_publisher(Imu, "imu/gyro", 10)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.create_subscription(Imu, "imu/data", self.on_imu, 20)
        self.create_subscription(String, "locomotion/state", self.on_state, 10)
        self.create_timer(0.02, self.tick)

    def on_cmd(self, m):
        vx, vy = m.linear.x, m.linear.y
        if not (math.isfinite(vx) and math.isfinite(vy)):
            vx, vy = 0.0, 0.0
        lx, ly, _ = self.limits
        self.cmd = (max(-lx, min(lx, vx)), max(-ly, min(ly, vy)))
        self.cmd_t = self.get_clock().now()

    def on_state(self, m):
        self.state = m.data

    def walking(self):
        return self.state == "walking" if self.state_gated else True

    def on_imu(self, m):
        q = m.orientation
        up_z = 1 - 2 * (q.x * q.x + q.y * q.y)               # the body's z axis, seen in the world: 1 when level
        tipped = math.acos(max(-1.0, min(1.0, up_z))) > self.max_tilt
        g = Imu()
        g.header = m.header
        g.orientation_covariance[0] = -1.0                    # no orientation in this message
        g.linear_acceleration_covariance[0] = -1.0
        g.angular_velocity = m.angular_velocity
        if tipped or self.state in ("fallen", "getting_up"):
            g.angular_velocity.x = g.angular_velocity.y = g.angular_velocity.z = 0.0
        g.angular_velocity_covariance = [1e-4, 0.0, 0.0, 0.0, 1e-4, 0.0, 0.0, 0.0, 1e-4]
        self.pub_gyro.publish(g)

    def tick(self):
        now = self.get_clock().now()
        vx = vy = 0.0
        if self.cmd_t is not None and (now - self.cmd_t).nanoseconds * 1e-9 < self.timeout and self.walking():
            vx, vy = self.cmd[0] * self.scale_x, self.cmd[1] * self.scale_y
        o = Odometry()
        o.header.stamp = now.to_msg()
        o.header.frame_id = "odom"
        o.child_frame_id = "base_link"
        o.twist.twist.linear.x, o.twist.twist.linear.y = vx, vy
        cov = [0.0] * 36
        cov[0] = cov[7] = self.var_v
        cov[14] = cov[21] = cov[28] = cov[35] = 1e6          # z, roll, pitch, yaw rate: not measured here
        o.twist.covariance = cov
        self.pub_odom.publish(o)


def main():
    rclpy.init()
    node = LegOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
