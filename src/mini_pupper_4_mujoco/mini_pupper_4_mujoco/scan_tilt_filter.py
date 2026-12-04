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

Some lidars (the LD06) return a slightly different number of beams every revolution; SLAM Toolbox keeps only the scans
whose count matches its first one and drops the rest. ``beams`` (0: off) resamples every full-circle scan onto that many
fixed directions, nearest beam first, so every scan reaches SLAM.

The costmaps get their own copy, ``scan_costmap``, only while the body is tilted less than ``costmap_max_tilt_deg``: on
stairs the levelled beams still draw obstacles that are not there (the body's own legs, a pose SLAM corrects a moment
later), and the planner then finds no way back. SLAM and the collision monitor keep every scan.

Subscribes  scan_raw (sensor_msgs/LaserScan), imu/data (sensor_msgs/Imu, orientation)
Publishes   scan, scan_costmap (sensor_msgs/LaserScan)
Parameters  lidar_yaw (rad, the lidar's yaw on the body, as in the URDF), max_drop (m), max_tilt_deg (deg; 0: no limit),
            beams (fixed beam count for a full-circle scan; 0: as received), costmap_max_tilt_deg (deg; 0: every scan)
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


def resample(m: LaserScan, beams: int) -> None:
    """A full-circle scan onto ``beams`` fixed directions from 0, nearest received beam each (in place)."""
    n = len(m.ranges)
    if n < 2 or m.angle_increment <= 0:
        return
    inc = 2 * math.pi / beams
    a = np.arange(beams) * inc
    idx = np.rint((a - m.angle_min) / m.angle_increment).astype(int) % n
    r = np.asarray(m.ranges, dtype=float)[idx]
    m.ranges = r.tolist()
    if len(m.intensities) == n:
        m.intensities = np.asarray(m.intensities, dtype=float)[idx].tolist()
    m.angle_min, m.angle_increment, m.angle_max = 0.0, inc, (beams - 1) * inc
    m.time_increment = m.scan_time / beams if m.scan_time > 0 else m.time_increment


class ScanLeveller(Node):
    def __init__(self):
        super().__init__("scan_tilt_filter")
        self.lidar_yaw = float(self.declare_parameter("lidar_yaw", -math.pi / 2).value)
        self.max_drop = float(self.declare_parameter("max_drop", 0.05).value)
        self.max_tilt_deg = float(self.declare_parameter("max_tilt_deg", 40.0).value)
        self.fixed_beams = int(self.declare_parameter("beams", 0).value)
        self.costmap_max_tilt = float(self.declare_parameter("costmap_max_tilt_deg", 5.0).value)
        self.costmap_held = 0
        self.R = None
        self.n_scans = self.removed = self.beams = self.tilted = 0
        self.pub = self.create_publisher(LaserScan, "scan", 10)
        self.pub_costmap = self.create_publisher(LaserScan, "scan_costmap", 10)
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
        if self.fixed_beams:
            resample(m, self.fixed_beams)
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
        if self.costmap_max_tilt <= 0 or self.R[2, 2] >= math.cos(math.radians(self.costmap_max_tilt)):
            self.pub_costmap.publish(m)
        else:
            self.costmap_held += 1
        self.n_scans += 1
        self.removed += int(drop.sum())
        self.beams += int(finite.sum())

    def report(self):
        self.get_logger().info(f"scans {self.n_scans}, beams removed as floor or obstacle hits "
                               f"{self.removed} of {self.beams}; scans dropped while tilted over "
                               f"{self.max_tilt_deg:g} deg: {self.tilted}; kept from the costmaps (tilted over "
                               f"{self.costmap_max_tilt:g} deg): {self.costmap_held}")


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
