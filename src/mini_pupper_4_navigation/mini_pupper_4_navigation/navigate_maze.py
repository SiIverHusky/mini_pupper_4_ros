#!/usr/bin/env python3
"""Send four waypoint goals through the Mini Pupper 4+ demonstration maze."""

import math
import signal
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from nav2_msgs.action import NavigateToPose


# x, y, final yaw. Each leg avoids asking the open-loop gait to follow a
# complicated diagonal path through space that has not been mapped yet.
WAYPOINTS = [
    (-1.6, 1.5, math.pi / 2.0),
    (0.5, 1.5, 0.0),
    (0.5, -1.6, -math.pi / 2.0),
    (1.6, -1.6, 0.0),
]


class MazeNavigator(Node):
    def __init__(self) -> None:
        super().__init__("maze_navigator")
        self.client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.active_handle = None
        self.active_result = None
        self.stop_requested = False

    @staticmethod
    def pose(x: float, y: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def navigate(self) -> bool:
        if not self.client.wait_for_server(timeout_sec=20.0):
            self.get_logger().error("Nav2 action server is unavailable")
            return False
        for index, (x, y, yaw) in enumerate(WAYPOINTS, start=1):
            goal = NavigateToPose.Goal()
            goal.pose = self.pose(x, y, yaw)
            self.get_logger().info(f"Waypoint {index}/{len(WAYPOINTS)}: ({x}, {y})")
            sent = self.client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, sent)
            self.active_handle = sent.result()
            if not self.active_handle.accepted:
                self.get_logger().error(f"Waypoint {index} was rejected")
                return False
            self.active_result = self.active_handle.get_result_async()
            deadline = time.monotonic() + 150.0
            while (
                rclpy.ok()
                and not self.active_result.done()
                and not self.stop_requested
            ):
                if time.monotonic() >= deadline:
                    self.get_logger().error(f"Waypoint {index} timed out")
                    self.cancel_active_goal()
                    return False
                rclpy.spin_once(self, timeout_sec=0.2)
            if self.stop_requested:
                self.cancel_active_goal()
                return False
            result = self.active_result.result()
            self.active_handle = None
            self.active_result = None
            if result.status != GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().error(
                    f"Waypoint {index} failed with action status {result.status}"
                )
                return False
            self.get_logger().info(f"Waypoint {index} reached")
        self.get_logger().info("Maze exit reached")
        return True

    def cancel_active_goal(self) -> None:
        """Cancel and wait for terminal status before allowing process exit."""
        if self.active_handle is None:
            return
        self.get_logger().info("Canceling active navigation goal")
        cancellation = self.active_handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self, cancellation, timeout_sec=5.0)
        if self.active_result is not None:
            rclpy.spin_until_future_complete(self, self.active_result, timeout_sec=5.0)
        self.active_handle = None
        self.active_result = None


def main() -> None:
    # Keep rclpy alive while Ctrl-C cancellation is sent to Nav2.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = MazeNavigator()

    def terminate(signum, frame):
        # Signal handlers only set a flag; raising inside rclpy can corrupt an
        # in-flight action message conversion.
        node.stop_requested = True

    signal.signal(signal.SIGINT, terminate)
    signal.signal(signal.SIGTERM, terminate)
    try:
        success = node.navigate()
    except KeyboardInterrupt:
        success = False
    finally:
        try:
            if rclpy.ok():
                node.cancel_active_goal()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    raise SystemExit(0 if success else 1)


if __name__ == "__main__":
    main()
