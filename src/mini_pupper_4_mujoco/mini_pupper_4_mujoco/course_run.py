# SPDX-License-Identifier: Apache-2.0
"""One scored run in the maze: send Nav2 a goal or a route, watch the simulator's true pose, report the result as JSON.

    ros2 run mini_pupper_4_mujoco course_run --ros-args -p target:=platform -p timeout:=240.0 -p out:=run1.json

target  platform      the raised goal platform (pass: the body standing on the platform), for the RL walker
        steps_foot    the foot of the steps (pass: the body within 0.12 m of it), for the Stanford gait, which cannot
                      climb the steps
        steps_route   the foot of the steps through waypoints on the passages' centre lines (NavigateThroughPoses),
                      for the Stanford gait; same pass test as steps_foot
Fails on a fall (tilt over 60 degrees), a Nav2 failure, or the timeout (simulated seconds).

Other layouts (``layout`` other than maze: maze_steps, maze_walls, u_maze, grid35, grid30): ``target`` is one of
the layout's targets (``course.LAYOUTS``); pass: Nav2 reports arrival and the true position is within the target's
radius (0.15 m; ``radius`` overrides it). The goal pose's heading is ``goal_yaw`` if given, else the target's own, else
the direction of travel from the start.

    ros2 run mini_pupper_4_mujoco course_run --ros-args -p layout:=u_maze -p target:=goal -p out:=run1.json

Every run's JSON has ``held_s``: the longest stretch (simulated seconds) while the goal was active with the true speed
under 0.01 m/s and the yaw rate under 0.05 rad/s (and ``held_from``, when it began). The robot's contact force on the
walls is in the bridge's recording (``record``), not in this JSON.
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

from . import course, scoring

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
        self.yaw = 0.0
        self.layout = self.declare_parameter("layout", "maze").value
        self.radius = float(self.declare_parameter("radius", 0.0).value)          # 0: the target's own
        self.goal_yaw = float(self.declare_parameter("goal_yaw", math.nan).value)   # rad; not set: see above
        self.planar = None           # a flat layout's target: (x, y, radius, yaw)
        if self.layout != "maze":
            targets = course.get_layout(self.layout).targets
            if self.target not in targets:
                raise SystemExit(f"course_run: layout {self.layout!r} has no target {self.target!r} "
                                 f"(it has: {', '.join(targets)})")
            self.planar = targets[self.target]
        self.held = scoring.Held()
        self.goal_active = False
        self.route = None if self.planar else ROUTES.get(self.target)
        self.client = (ActionClient(self, NavigateThroughPoses, "navigate_through_poses") if self.route else
                       ActionClient(self, NavigateToPose, "navigate_to_pose"))

    def on_truth(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        up_z = 1 - 2 * (q.x * q.x + q.y * q.y)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, up_z))))
        self.tilt_max = max(self.tilt_max, tilt)
        self.pose = (p.x, p.y, p.z, tilt)
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.goal_active:
            v = m.twist.twist
            self.held.update(t, math.hypot(v.linear.x, v.linear.y), v.angular.z)
        if not self.path or t - self.path[-1][0] >= 1.0:
            self.path.append((round(t, 2), round(p.x, 3), round(p.y, 3), round(p.z, 3)))

    def passed(self):
        x, y, z, _ = self.pose
        if self.planar:
            return scoring.within(x, y, self.planar, self.radius)
        if self.target == "platform":
            return course.on_goal(x, y, z)
        tx, ty, _ = TARGETS["steps_foot"]
        return math.hypot(x - tx, y - ty) < 0.12

    def run(self):
        res = {"target": self.target, "layout": self.layout, "result": None}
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
        if self.planar:
            gx, gy = self.planar[0], self.planar[1]
            gyaw = scoring.goal_yaw(self.pose[:2], self.planar, self.goal_yaw)
            goal = NavigateToPose.Goal()
            goal.pose = pose(gx, gy, gyaw)
            res.update(goal=[round(gx, 4), round(gy, 4), round(gyaw, 4)], radius=self.radius or self.planar[2],
                       start=[round(v, 3) for v in self.pose[:2]] + [round(self.yaw, 3)])
        elif self.route:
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
        self.goal_active = True
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            elapsed = (self.get_clock().now() - t0).nanoseconds * 1e-9
            if self.pose and self.pose[3] > 60:
                res["result"] = "fall"
                break
            # The maze's targets pass on arrival (on the platform); a flat layout's target passes when Nav2 says it
            # arrived and the robot really is within the radius.
            if self.pose and not self.planar and self.passed():
                res["result"] = "pass"
                break
            if result_fut.done():
                st = result_fut.result().status
                res["result"] = "pass" if (st == GoalStatus.STATUS_SUCCEEDED and self.passed()) else f"nav2_status_{st}"
                break
            if elapsed > self.timeout:
                res["result"] = "timeout"
                break
        self.goal_active = False
        if not result_fut.done():
            handle.cancel_goal_async()
        if self.planar and self.pose:
            res["dist"] = round(math.hypot(self.pose[0] - self.planar[0], self.pose[1] - self.planar[1]), 3)
        res.update(sim_s=round((self.get_clock().now() - t0).nanoseconds * 1e-9, 1),
                   wall_s=round(time.monotonic() - wall0, 1), final=self.pose and [round(v, 3) for v in self.pose],
                   tilt_max=round(self.tilt_max, 1), path=self.path, held_s=round(self.held.longest, 2),
                   held_from=self.held.longest_from and round(self.held.longest_from, 2))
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
