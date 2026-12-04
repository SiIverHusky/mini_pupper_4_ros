# SPDX-License-Identifier: Apache-2.0
"""Leg odometry from the walking command, the way the real robot can have it.

The gaits are open loop: they step at the speed they are told. So the speed the robot makes is estimated from the command the
gait executes (clipped and timed out as the gait does), times a measured scale per gait, and published as `odom/raw`.
The heading comes from the gyro: `imu/gyro` carries its turn rate about the vertical (the gyro along the world's "up", from
the IMU's orientation), which stays right while the robot is tipped over or getting up. An EKF (robot_localization) fuses
the two into `/odom` and `odom` -> `base_link`.

stall:=log|on watches for a walker walking in place (``stall_watch.py``: the lidar's range straight ahead stays put while a
forward walk is commanded), logs it and publishes `stall`; with "on" the forward speed counts as zero while stalled, so
Nav2's progress check fails and its recovery (back up, try again) runs. Backward motion still counts.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, String

from mini_pupper_4_bringup.stall_watch import StallWatch, ahead_range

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
        if gait == "rl":                     # the walker's forward cap, when raised (vx_max, up to 0.20)
            self.limits = ((max(self.limits[0], min(0.20, float(self.declare_parameter("vx_max", 0.12).value))),)
                           + tuple(self.limits[1:]))
        self.timeout = GAITS[gait]["timeout"]
        self.scale_x = float(self.declare_parameter("scale_x", 1.0).value)
        self.scale_y = float(self.declare_parameter("scale_y", 1.0).value)
        self.var_v = float(self.declare_parameter("speed_variance", 0.0004).value)
        self.cmd = (0.0, 0.0)
        self.cmd_wz = 0.0
        self.cmd_t = None
        self.state = "walking" if gait != "rl" else "standing"   # only the RL walker reports its state
        self.state_gated = gait == "rl"
        self.pub_odom = self.create_publisher(Odometry, "odom/raw", 10)
        self.pub_gyro = self.create_publisher(Imu, "imu/gyro", 10)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.create_subscription(Imu, "imu/data", self.on_imu, 20)
        self.create_subscription(String, "locomotion/state", self.on_state, 10)
        self.create_timer(0.02, self.tick)
        self.stall_mode = str(self.declare_parameter("stall", "off").value)
        self.watch = None
        if self.stall_mode in ("log", "on"):
            p = lambda n, v: float(self.declare_parameter(n, v).value)
            self.watch = StallWatch(window=p("stall_window", 5.0), min_change=p("stall_min_change", 0.03),
                                    max_turn=p("stall_max_turn", 0.4), hold=p("stall_hold", 3.0))
            self.ahead = math.radians(p("stall_ahead_deg", 90.0))     # base +x in the lidar's frame (mounted at yaw -90 deg)
            self.max_range = p("stall_max_range", 4.0)   # pitched up on a step the beam clears the walls; the room is as still
            self.pub_stall = self.create_publisher(Bool, "stall", 10)
            self.create_subscription(LaserScan, "scan_raw", self.on_scan, qos_profile_sensor_data)
            self.get_logger().info(f"stall watch: {self.stall_mode}")

    def on_cmd(self, m):
        vx, vy = m.linear.x, m.linear.y
        if not (math.isfinite(vx) and math.isfinite(vy)):
            vx, vy = 0.0, 0.0
        lx, ly, _ = self.limits
        self.cmd = (max(-lx, min(lx, vx)), max(-ly, min(ly, vy)))
        self.cmd_wz = m.angular.z if math.isfinite(m.angular.z) else 0.0
        self.cmd_t = self.get_clock().now()

    def on_scan(self, m):
        now = self.get_clock().now()
        fresh = self.cmd_t is not None and (now - self.cmd_t).nanoseconds * 1e-9 < self.timeout
        rng = ahead_range(m.ranges, m.angle_min, m.angle_increment, self.ahead, max_range=self.max_range)
        ev = self.watch.update(now.nanoseconds * 1e-9, rng, self.cmd[0] if fresh else 0.0,
                               self.cmd_wz if fresh else 0.0, self.walking())
        if ev == "stall":
            self.get_logger().warn(f"stall: walking in place (range ahead {rng:.2f} m unchanged; "
                                   f"{'forward odometry held at zero' if self.stall_mode == 'on' else 'log only'})")
        elif ev == "clear":
            self.get_logger().info("stall: cleared")
        if ev:
            self.pub_stall.publish(Bool(data=ev == "stall"))

    def on_state(self, m):
        self.state = m.data

    def walking(self):
        return self.state == "walking" if self.state_gated else True

    def on_imu(self, m):
        q = m.orientation
        # The world's "up" seen in the body frame (third row of the body-to-world rotation): the gyro along it is the turn
        # rate about the vertical, valid at any tilt; the body's own z axis tips over with the robot
        up = (2 * (q.x * q.z - q.w * q.y), 2 * (q.y * q.z + q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y))
        w = m.angular_velocity
        g = Imu()
        g.header = m.header
        g.header.frame_id = "base_link"                       # the yaw rate below is already about the vertical
        g.orientation_covariance[0] = -1.0                    # no orientation in this message
        g.linear_acceleration_covariance[0] = -1.0
        g.angular_velocity.z = w.x * up[0] + w.y * up[1] + w.z * up[2]
        g.angular_velocity_covariance = [1e-4, 0.0, 0.0, 0.0, 1e-4, 0.0, 0.0, 0.0, 1e-4]
        self.pub_gyro.publish(g)

    def tick(self):
        now = self.get_clock().now()
        vx = vy = 0.0
        if self.cmd_t is not None and (now - self.cmd_t).nanoseconds * 1e-9 < self.timeout and self.walking():
            vx, vy = self.cmd[0] * self.scale_x, self.cmd[1] * self.scale_y
            if self.stall_mode == "on" and self.watch.stalled and vx > 0.0:
                vx = 0.0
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
