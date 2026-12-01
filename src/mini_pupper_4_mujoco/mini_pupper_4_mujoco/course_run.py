# SPDX-License-Identifier: Apache-2.0
"""One scored run in the maze: send Nav2 a goal or a route, watch the simulator's true pose, report the result as JSON.

    ros2 run mini_pupper_4_mujoco course_run --ros-args -p target:=platform -p timeout:=240.0 -p out:=run1.json

target  platform      the raised goal platform (pass: the body standing on the platform), for the RL walker
        steps_foot    the foot of the steps (pass: the body within 0.12 m of it), for the Stanford gait, which cannot
                      climb the steps
        steps_route   the foot of the steps through waypoints on the passages' centre lines (NavigateThroughPoses),
                      for the Stanford gait; same pass test as steps_foot
Fails on a fall (tilt over 60 degrees), a Nav2 failure, or the timeout (simulated seconds).
"""
import json
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node

from . import course

# Goals (x, y, yaw) in the map frame, which is the world frame here (odometry is the simulator's true pose).
TARGETS = {
    # 0.10 m below the platform's centre: a goal at y = 0 lies on the line of the upper wall section's bottom edge,
    # which draws the last stretch of the path along that section's corner.
    "platform": (course.GOAL_XY[0], course.GOAL_XY[1] - 0.10, 0.0),
    "steps_foot": (0.900 - 0.725 - 0.12, -0.175, 0.0),   # 0.12 m before the first riser, mid lower passage
}

# Routes (NavigateThroughPoses). The upper passage's centre line is y 0.175 and the lower passage's y -0.175. The
# route turns down early and wide, at (-0.06, 0.12), 0.17 m from the lower wall section's corner (-0.175, 0), and
# crosses the mound, which fills most of the middle area.
ROUTES = {
    "steps_route": [(-0.45, 0.175, 0.0), (-0.275, 0.175, 0.0), (-0.06, 0.12, -0.8), (0.0, -0.10, -math.pi / 4),
                    (0.055, -0.175, 0.0)],
}


class CourseRun(Node):
    def __init__(self):
        super().__init__("course_run")
        self.target = self.declare_parameter("target", "platform").value
        self.timeout = float(self.declare_parameter("timeout", 240.0).value)
        self.out = self.declare_parameter("out", "").value
        self.set_parameters([rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.pose = None
        self.tilt_max = 0.0
        self.path = []
        self.create_subscription(Odometry, "ground_truth/odom", self.on_truth, 10)
        self.route = ROUTES.get(self.target)
        self.client = (ActionClient(self, NavigateThroughPoses, "navigate_through_poses") if self.route else
                       ActionClient(self, NavigateToPose, "navigate_to_pose"))

    def on_truth(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        up_z = 1 - 2 * (q.x * q.x + q.y * q.y)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, up_z))))
        self.tilt_max = max(self.tilt_max, tilt)
        self.pose = (p.x, p.y, p.z, tilt)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if not self.path or t - self.path[-1][0] >= 1.0:
            self.path.append((round(t, 2), round(p.x, 3), round(p.y, 3), round(p.z, 3)))

    def passed(self):
        x, y, z, _ = self.pose
        if self.target == "platform":
            return course.on_goal(x, y, z)
        tx, ty, _ = TARGETS["steps_foot"]
        return math.hypot(x - tx, y - ty) < 0.12

    def run(self):
        res = {"target": self.target, "result": None}
        if not self.client.wait_for_server(timeout_sec=120.0):
            res["result"] = "nav2_unavailable"
            return res
        while self.pose is None and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.2)
        def pose(gx, gy, gyaw):
            ps = PoseStamped()
            ps.header.frame_id = "map"
            ps.pose.position.x, ps.pose.position.y = gx, gy
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(gyaw / 2), math.cos(gyaw / 2)
            return ps
        if self.route:
            goal = NavigateThroughPoses.Goal()
            goal.poses = [pose(*w) for w in self.route]
        else:
            goal = NavigateToPose.Goal()
            goal.pose = pose(*TARGETS[self.target])
        t0 = self.get_clock().now()
        wall0 = time.monotonic()
        fut = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=30.0)
        handle = fut.result()
        if handle is None or not handle.accepted:
            res["result"] = "goal_rejected"
            return res
        result_fut = handle.get_result_async()
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            elapsed = (self.get_clock().now() - t0).nanoseconds * 1e-9
            if self.pose and self.pose[3] > 60:
                res["result"] = "fall"
                break
            if self.pose and self.passed():
                res["result"] = "pass"
                break
            if result_fut.done():
                st = result_fut.result().status
                res["result"] = "pass" if (st == GoalStatus.STATUS_SUCCEEDED and self.passed()) else f"nav2_status_{st}"
                break
            if elapsed > self.timeout:
                res["result"] = "timeout"
                break
        if not result_fut.done():
            handle.cancel_goal_async()
        res.update(sim_s=round((self.get_clock().now() - t0).nanoseconds * 1e-9, 1),
                   wall_s=round(time.monotonic() - wall0, 1), final=self.pose and [round(v, 3) for v in self.pose],
                   tilt_max=round(self.tilt_max, 1), path=self.path)
        return res


def main():
    rclpy.init()
    node = CourseRun()
    res = node.run()
    print(json.dumps({k: v for k, v in res.items() if k != "path"}))
    if node.out:
        with open(node.out, "w") as f:
            json.dump(res, f, indent=1)
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if res["result"] == "pass" else 1)


if __name__ == "__main__":
    main()
