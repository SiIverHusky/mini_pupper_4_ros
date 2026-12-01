# SPDX-License-Identifier: Apache-2.0
"""ROS 2 node: level the lidar's scans with the IMU, for a robot that tilts as it walks over obstacles.

A 2D lidar tilts with the body. On a ridge or a step, some beams hit the floor or the obstacle ahead, and the map
and the costmaps fill with walls that are not there. Dropping tilted scans altogether starves SLAM: its map -> odom
transform is stamped from the scans and goes stale while the robot climbs.

Instead, every scan is passed on, levelled: for each beam, the IMU's attitude gives how far below the lidar the hit
point lies. A beam that lands more than ``max_drop`` below the lidar (the floor, the ridge, the mound, a step) is
removed (+inf); a beam that stays near the lidar's height (a wall) is kept, with its range shortened to the
horizontal distance.

While the body is tilted more than ``max_tilt_deg`` (default 40 degrees; walking over the maze's obstacles tilts it
less than about 32), the robot has fallen and no scans are sent at all: a lying robot's lidar is only a few
centimetres above the floor, so its floor hits would pass as walls and block the planner after the robot gets up.

Subscribes  scan_raw (sensor_msgs/LaserScan), imu/data (sensor_msgs/Imu, orientation)
Publishes   scan (sensor_msgs/LaserScan)
Parameters  lidar_yaw (rad, the lidar's yaw on the body, as in the URDF), max_drop (m), max_tilt_deg (deg; 0: no limit)
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan


def quat_to_mat(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


class ScanLeveller(Node):
    def __init__(self):
        super().__init__("scan_tilt_filter")
        self.lidar_yaw = float(self.declare_parameter("lidar_yaw", -math.pi / 2).value)
        self.max_drop = float(self.declare_parameter("max_drop", 0.05).value)
        self.max_tilt_deg = float(self.declare_parameter("max_tilt_deg", 40.0).value)
        self.R = None
        self.n_scans = self.removed = self.beams = self.tilted = 0
        self.pub = self.create_publisher(LaserScan, "scan", 10)
        self.create_subscription(Imu, "imu/data", self.on_imu, 20)
        self.create_subscription(LaserScan, "scan_raw", self.on_scan, 10)
        self.create_timer(10.0, self.report)
        self.cache = None

    def on_imu(self, m: Imu):
        q = m.orientation
        self.R = quat_to_mat(q.w, q.x, q.y, q.z)

    def on_scan(self, m: LaserScan):
        if self.R is None:
            return
        if self.max_tilt_deg > 0 and self.R[2, 2] < math.cos(math.radians(self.max_tilt_deg)):
            self.tilted += 1                               # fallen: no scan
            return
        n = len(m.ranges)
        if self.cache is None or self.cache[0] != (n, m.angle_min, m.angle_increment):
            a = m.angle_min + np.arange(n) * m.angle_increment + self.lidar_yaw      # beam directions in the body frame
            self.cache = ((n, m.angle_min, m.angle_increment), np.stack([np.cos(a), np.sin(a), np.zeros(n)], 1))
        dirs = self.cache[1] @ self.R.T                    # in a level frame (the IMU's world frame)
        dz = dirs[:, 2]
        horiz = np.sqrt(np.maximum(0.0, 1.0 - dz * dz))
        r = np.asarray(m.ranges, dtype=float)
        finite = np.isfinite(r)
        drop = finite & (-r * dz > self.max_drop)
        out = np.where(finite, r * horiz, r)
        out[drop] = math.inf
        m.ranges = out.tolist()
        self.pub.publish(m)
        self.n_scans += 1
        self.removed += int(drop.sum())
        self.beams += int(finite.sum())

    def report(self):
        self.get_logger().info(f"scans {self.n_scans}, beams removed as floor or obstacle hits "
                               f"{self.removed} of {self.beams}; scans dropped while tilted over "
                               f"{self.max_tilt_deg:g} deg: {self.tilted}")


def main():
    rclpy.init()
    node = ScanLeveller()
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
