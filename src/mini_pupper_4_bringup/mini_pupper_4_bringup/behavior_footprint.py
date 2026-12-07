# SPDX-License-Identifier: Apache-2.0
"""The footprint Nav2's behaviours (the back-up) check against the costmap: `behavior_footprint`, in base_link, 5 Hz.

Nav2's back-up checks the robot's current pose first, with the footprint it is given, and refuses at once ("Collision
Ahead") if any cell under the footprint's outline is lethal. With the costmap's padded footprint a wall beside the robot
refuses every back-up, which is when the robot needs one. This node gives the behaviour server (`local_footprint_topic`)
the body a little inset instead (x -0.09..0.10, y +-0.05 m), so a robot against a wall can back away from it. The
controller, the planner and the collision monitor keep their own footprints.

A tilt gate: neither the costmap nor the collision monitor can see a drop behind the robot (a step's edge, the platform's
side). So while the robot is on, or has just come off, stairs or a slope (the 1 s mean of the body's tilt from the IMU's
orientation over ``tilt_deg``, within the last ``tilt_hold_s``), the footprint published is a square larger than the local
costmap (``refuse_half_size``): every point off the costmap counts as lethal, so every back-up is refused. The tilt is the
walker's climb measure (the angle between the body's up and the world's up).

    ros2 run mini_pupper_4_bringup behavior_footprint
"""
import math
import re
from collections import deque

import rclpy
from geometry_msgs.msg import Point32, PolygonStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def used_by(nav2_params_path):
    """Does this Nav2 parameters file give the behaviour server this node's topic?"""
    with open(nav2_params_path) as f:
        return re.search(r"^\s*local_footprint_topic:\s*/?behavior_footprint\b", f.read(), re.M) is not None


def tilt_deg(qw, qx, qy, qz):
    """The angle between the body's up and the world's up (deg), from an orientation quaternion."""
    up_z = 1.0 - 2.0 * (qx * qx + qy * qy)
    return math.degrees(math.acos(max(-1.0, min(1.0, up_z))))


class TiltGate:
    """Is the robot tilted now or was it recently? The 1 s mean of the tilt over ``limit_deg`` within the last ``hold_s``."""

    def __init__(self, limit_deg=9.0, window_s=1.0, hold_s=5.0):
        self.limit, self.window, self.hold = limit_deg, window_s, hold_s
        self.samples = deque()      # (t, tilt)
        self.total = 0.0
        self.last_over = None       # time the mean was last over the limit

    def push(self, t, tilt):
        self.samples.append((t, tilt))
        self.total += tilt
        while self.samples and self.samples[0][0] < t - self.window:
            self.total -= self.samples.popleft()[1]
        mean = self.total / len(self.samples)
        if mean > self.limit:
            self.last_over = t
        return mean

    def tilted(self, t):
        return self.last_over is not None and t - self.last_over <= self.hold


def box(x_min, x_max, y_half):
    return [(x_min, -y_half), (x_max, -y_half), (x_max, y_half), (x_min, y_half)]


class BehaviorFootprint(Node):
    def __init__(self):
        super().__init__("behavior_footprint")
        p = lambda name, default: self.declare_parameter(name, default).value   # noqa: E731
        self.frame = p("frame_id", "base_link")
        self.body = box(p("x_min", -0.09), p("x_max", 0.10), p("y_half", 0.05))
        r = p("refuse_half_size", 5.0)      # m: beyond the local costmap (3 x 3 m), so the back-up is always refused
        self.refuse = box(-r, r, r)
        # 9 deg: at 6 the back-ups that freed the walker after the maze's ridge were refused (simulation)
        self.gate = TiltGate(p("tilt_deg", 9.0), p("tilt_window_s", 1.0), p("tilt_hold_s", 5.0))
        self.gated = False
        self.imu_seen = False
        self.pub = self.create_publisher(PolygonStamped, "behavior_footprint", 10)
        self.create_subscription(Imu, "imu/data", self.on_imu, qos_profile_sensor_data)
        self.create_timer(1.0 / p("rate", 5.0), self.tick)
        self.get_logger().info(
            f"behaviour footprint x {self.body[0][0]:g}..{self.body[1][0]:g} y +-{self.body[2][1]:g} m in {self.frame}; "
            f"no back-up while the 1 s mean tilt was over {self.gate.limit:g} deg in the last {self.gate.hold:g} s")

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_imu(self, msg):
        o = msg.orientation
        self.imu_seen = True
        self.gate.push(self.now_s(), tilt_deg(o.w, o.x, o.y, o.z))

    def tick(self):
        now = self.get_clock().now()
        gated = self.gate.tilted(now.nanoseconds * 1e-9)
        if gated != self.gated:
            self.get_logger().info("tilted recently: back-ups refused" if gated else "level for a while: back-ups allowed")
            self.gated = gated
        if not self.imu_seen:
            self.get_logger().warn("no imu/data yet: the tilt gate is open", throttle_duration_sec=10.0)
        msg = PolygonStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.frame
        msg.polygon.points = [Point32(x=float(x), y=float(y), z=0.0) for x, y in (self.refuse if gated else self.body)]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = BehaviorFootprint()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
