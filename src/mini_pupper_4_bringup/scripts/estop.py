#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""E-stop for the robot: publishes std_msgs/Bool true on /estop (the driver turns the servos off at once).

    python3 estop.py          # keep this open in a second terminal: every Enter sends the e-stop at once
    python3 estop.py --now    # send it once and exit (start_robot.sh uses this)

The node is up before you press anything, so the e-stop goes out without ROS start-up delay. Ctrl-C quits.
"""
import argparse
import os
import sys
import time

import rclpy
from std_msgs.msg import Bool


def send(node, pub, n=10):
    for _ in range(n):
        pub.publish(Bool(data=True))
        rclpy.spin_once(node, timeout_sec=0.02)
    node.get_logger().warn("e-stop sent")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--now", action="store_true", help="send once and exit")
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("estop_button")
    pub = node.create_publisher(Bool, "/estop", 10)
    try:
        if a.now:
            end = time.monotonic() + 2.0                      # give discovery up to 2 s to find the driver
            while pub.get_subscription_count() == 0 and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
            found = pub.get_subscription_count() > 0
            send(node, pub)
            return 0 if found else 1
        end = time.monotonic() + 3.0
        while pub.get_subscription_count() == 0 and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        n = pub.get_subscription_count()
        dom = os.environ.get("ROS_DOMAIN_ID", "0 (unset)")
        if n == 0:
            print(f"WARNING: no driver is listening on ROS domain {dom}. Start the driver first, and check this terminal's "
                  "ROS_DOMAIN_ID and RMW_IMPLEMENTATION match the robot's (an e-stop sent now reaches nothing).", flush=True)
        print(f"E-STOP ready ({n} driver(s) listening, domain {dom}): press Enter to turn the servos off (Ctrl-C quits)",
              flush=True)
        import select
        while True:
            m = pub.get_subscription_count()
            if m != n:                                         # say every change: a driver came up, or went away
                n = m
                print(f"  now {n} driver(s) listening on domain {dom}", flush=True)
            rclpy.spin_once(node, timeout_sec=0.0)
            ready, _, _ = select.select([sys.stdin], [], [], 0.2)
            if not ready:
                continue
            if sys.stdin.readline() == "":
                time.sleep(0.2)
                continue
            send(node, pub)
            print("E-STOP sent (%d driver(s) listening). Enter sends it again." % pub.get_subscription_count(), flush=True)
    except KeyboardInterrupt:
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
