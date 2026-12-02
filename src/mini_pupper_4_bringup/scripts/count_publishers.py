#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Print how many publishers a topic has, waiting up to --wait seconds for discovery to find at least one.
    python3 count_publishers.py /joint_trajectory_controller/joint_trajectory --wait 15"""
import argparse
import time

import rclpy

ap = argparse.ArgumentParser()
ap.add_argument("topic")
ap.add_argument("--wait", type=float, default=15.0)
a = ap.parse_args()
rclpy.init()
node = rclpy.create_node("count_publishers")
end = time.monotonic() + a.wait
n = 0
while time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
    n = len(node.get_publishers_info_by_topic(a.topic))
    if n:
        t1 = time.monotonic() + 1.0          # a second more: a second publisher would show up too
        while time.monotonic() < t1:
            rclpy.spin_once(node, timeout_sec=0.1)
        n = len(node.get_publishers_info_by_topic(a.topic))
        break
print(n)
node.destroy_node()
rclpy.shutdown()
