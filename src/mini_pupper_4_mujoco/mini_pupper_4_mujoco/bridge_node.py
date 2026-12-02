# SPDX-License-Identifier: Apache-2.0
"""ROS 2 node: Mini Pupper 4 SKU2 in the maze, simulated in MuJoCo, with the topics of the real robot's drivers.

Publishes
  /clock                    rosgraph_msgs/Clock          every 5 ms of simulated time
  /joint_states             sensor_msgs/JointState       200 Hz (the servo board's 5 ms state rate)
  /imu/data                 sensor_msgs/Imu              100 Hz, frame imu_link (orientation, gyro, accelerometer)
  /scan_raw                 sensor_msgs/LaserScan        10 Hz, frame lidar_link, 450 beams, 0.02-8 m (an LD06)
  /ground_truth/odom        nav_msgs/Odometry            50 Hz, the simulator's true pose of base_link
  tf odom -> base_link      the true pose, only with ground_truth_tf:=true
Subscribes
  /joint_trajectory_controller/joint_trajectory  trajectory_msgs/JointTrajectory: joint targets (the first point
                            is applied), the topic the Stanford controller publishes to
  /mujoco/reset             std_msgs/Empty: put the robot back at the spawn pose (lying, if it started lying)
  /mujoco/reset_pose        std_msgs/String: put the robot back at the spawn point, standing ("" or "stand") or lying
                            in one of the fallen poses of ``sim.FALLEN_POSES`` (left, right, back, nose, midfall)
  /mujoco/push              geometry_msgs/Vector3: a push, (x, y) m/s added to the base's velocity in the body's yaw
                            frame (x forward, y left); z is ignored
Parameters
  spawn_pose                "" (standing) or a fallen pose to start in, for testing the get-up
  imu_attitude              "simulator": the IMU's true orientation; "filter": the orientation the robot can estimate,
                            roll and pitch from the robot runner's complementary filter (``GravityFilter`` from mp4_rl)
                            and yaw integrated from the gyro
  gyro_bias, gyro_noise     with imu_attitude "filter": a constant bias (rad/s, x y z) and white noise (rad/s, one
                            sigma) added to the published gyro, as a real IMU has
  layout                    the course (``course.LAYOUTS``): maze (the default), maze_walls, maze_steps, u_maze,
                            grid35, grid30; ``spawn`` is one of that layout's starts (an unknown name is an error)
  servo_kp_scale            the servos' position gain times this (1.0: as identified; 0.5: softer)
  record                    an .npz path: about 30 Hz of simulated time, with t, qpos, spawn, layout, and the robot's
                            contact force on the layout's walls over each sample's 35 ms (wall_f the largest,
                            wall_f_mean the mean, N), for render_run and scoring
"""
import math
import threading
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped, Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Empty, String
from tf2_ros import TransformBroadcaster
from trajectory_msgs.msg import JointTrajectory

from .sim import FALLEN_POSES, JOINT_NAMES, Sim
from . import course


def stamp(t: float) -> Time:
    ns = int(round(t * 1e9))           # round to whole nanoseconds first, so the nanosecond field never reaches 1e9
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


class Bridge(Node):
    def __init__(self):
        super().__init__("mujoco_bridge")
        p = self.declare_parameters("", [
            ("course", True), ("steps", True), ("spawn", "left_bottom"), ("spawn_x", float("nan")),
            ("spawn_y", float("nan")), ("spawn_yaw", 0.0), ("delay_ms", 13), ("real_time_factor", 1.0),
            ("ground_truth_tf", False), ("lidar_xyz", [0.0434, 0.0, 0.045]), ("lidar_yaw", -math.pi / 2),
            ("seed", 0), ("record", ""), ("spawn_pose", ""), ("layout", "maze"),
            ("lidar_range_min", 0.02),    # m; the LD06 driver publishes ranges from 0.02 m
            ("imu_attitude", "simulator"), ("gyro_bias", [0.0, 0.0, 0.0]), ("gyro_noise", 0.0), ("servo_kp_scale", 1.0)])
        g = {x.name: x.value for x in p}
        try:
            course.get_layout(str(g["layout"]))
        except KeyError as e:
            raise SystemExit(f"mujoco_bridge: {e.args[0]}") from None
        self.sim = Sim(with_course=g["course"], steps=g["steps"], delay_ms=int(g["delay_ms"]),
                       lidar_xyz=g["lidar_xyz"], lidar_yaw=g["lidar_yaw"], seed=int(g["seed"]),
                       lidar_range=(float(g["lidar_range_min"]), 8.0), layout=str(g["layout"]))
        self.layout = str(g["layout"])
        self.sim.bank.kp_scale = float(g["servo_kp_scale"])     # servos stiffer or softer than identified
        if not math.isnan(g["spawn_x"]):
            sx, sy, syaw = g["spawn_x"], g["spawn_y"], g["spawn_yaw"]
        else:
            try:
                sx, sy, syaw = course.get_start(self.layout, g["spawn"])
            except KeyError as e:
                raise SystemExit(f"mujoco_bridge: {e.args[0]}") from None
        self.spawn = (sx, sy, syaw)
        self.rtf = float(g["real_time_factor"])
        self.gt_tf = bool(g["ground_truth_tf"])
        self.imu_filter = g["imu_attitude"] == "filter"
        self.gyro_bias = np.asarray(g["gyro_bias"], dtype=float)
        self.gyro_noise = float(g["gyro_noise"])
        self.imu_rng = np.random.default_rng(int(g["seed"]) + 1)
        if self.imu_filter:
            from mp4_rl.deploy.runner.estimators import GravityFilter
            self.gravity = GravityFilter()
            self.yaw_est = self.spawn[2]
            self.imu_t = None
        self.lock = threading.Lock()
        self.pending_targets = None
        self.pending_reset = None           # None, or the pose to reset to ("": standing)
        self.pending_push = None
        self.spawn_pose = str(g["spawn_pose"])
        self.reset_to(self.spawn_pose)
        # Recording for videos: the full state at about 30 Hz of simulated time, saved to an .npz (see render_run).
        self.record = g["record"]
        self.rec_t, self.rec_q, self.rec_f = [], [], []

        self.pub_clock = self.create_publisher(Clock, "/clock", 10)
        self.pub_js = self.create_publisher(JointState, "joint_states", 10)
        self.pub_imu = self.create_publisher(Imu, "imu/data", 10)
        self.pub_scan = self.create_publisher(LaserScan, "scan_raw", 10)   # reliable: works with reliable and best-effort readers
        self.pub_gt = self.create_publisher(Odometry, "ground_truth/odom", 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(JointTrajectory, "/joint_trajectory_controller/joint_trajectory", self.on_traj, 10)
        self.create_subscription(Empty, "/mujoco/reset", self.on_reset, 10)
        self.create_subscription(String, "/mujoco/reset_pose", self.on_reset_pose, 10)
        self.create_subscription(Vector3, "/mujoco/push", self.on_push, 10)
        self.index = {n: i for i, n in enumerate(JOINT_NAMES)}
        self.wall_rtf = 0.0
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()
        self.get_logger().info(f"MuJoCo {self.layout} ready: spawn {self.spawn}, delay {g['delay_ms']} ms, "
                               f"real-time factor target {self.rtf}, ground-truth tf {self.gt_tf}")

    # ------------------------------------------------------------------ inputs
    def on_traj(self, msg: JointTrajectory):
        if not msg.points:
            return
        q, _ = self.sim.joints()
        q = q.copy()
        for name, pos in zip(msg.joint_names, msg.points[0].positions):
            i = self.index.get(name)
            if i is not None:
                q[i] = pos
        with self.lock:
            self.pending_targets = q

    def on_reset(self, _msg):
        with self.lock:
            self.pending_reset = self.spawn_pose

    def on_reset_pose(self, msg: String):
        pose = "" if msg.data in ("", "stand") else msg.data
        if pose and pose not in FALLEN_POSES:
            self.get_logger().warn(f"/mujoco/reset_pose: unknown pose {msg.data!r} (known: {', '.join(FALLEN_POSES)})")
            return
        with self.lock:
            self.pending_reset = pose

    def on_push(self, msg: Vector3):
        if not (math.isfinite(msg.x) and math.isfinite(msg.y)):
            return
        with self.lock:
            self.pending_push = (float(msg.x), float(msg.y))

    def reset_to(self, pose: str):
        """Reset the robot; the simulated time goes on (/clock never jumps back)."""
        t = self.sim.d.time
        if pose:
            self.sim.reset_fallen(pose, *self.spawn)
        else:
            self.sim.reset(*self.spawn)
        self.sim.d.time = t
        self.sim.t = float(t)
        if self.imu_filter:                 # the attitude estimate starts again from the new pose
            from mp4_rl.deploy.runner.estimators import GravityFilter
            self.gravity, self.yaw_est, self.imu_t = GravityFilter(), self.spawn[2], None

    # ------------------------------------------------------------------ simulation loop
    def loop(self):
        sim = self.sim
        wall0, sim0, last_report = time.monotonic(), sim.t, time.monotonic()
        k = 0
        while rclpy.ok():
            with self.lock:
                tgt, self.pending_targets = self.pending_targets, None
                rst, self.pending_reset = self.pending_reset, None
                push, self.pending_push = self.pending_push, None
            if rst is not None:
                self.reset_to(rst)
                wall0, sim0 = time.monotonic(), sim.t
                self.get_logger().info(f"reset to {rst or 'standing'} at {self.spawn}")
            if push is not None:
                sim.push(*push)
                self.get_logger().info(f"push {push} m/s (body yaw frame) at sim {sim.t:.2f} s")
            if tgt is not None:
                sim.set_joint_targets(tgt)
            sim.step(5)                                     # 5 ms of physics per round
            k += 1
            t = sim.t
            self.publish_clock(t)
            self.publish_joints(t)
            if k % 2 == 0:
                self.publish_imu(t)
            if k % 4 == 0:
                self.publish_truth(t)
            if k % 20 == 0:
                self.publish_scan(t)
            if self.record and k % 7 == 0:                  # every 35 ms: about 30 frames a second
                self.rec_t.append(t)
                self.rec_q.append(sim.d.qpos.copy())
                self.rec_f.append(sim.take_wall_force())    # (largest, mean) over the 35 ms since the last sample
                if len(self.rec_t) % 150 == 0:
                    self.save_record()
            # Keep pace with the wall clock times the real-time factor; if the machine is slower, run as fast as it can.
            ahead = (t - sim0) / self.rtf - (time.monotonic() - wall0)
            if ahead > 0:
                time.sleep(ahead)
            now = time.monotonic()
            if now - last_report > 10.0:
                self.wall_rtf = (t - sim0) / max(1e-9, now - wall0)
                self.get_logger().info(f"sim {t:7.1f} s, real-time factor {self.wall_rtf:.2f}"
                                       + (", FALLEN" if sim.fallen() else ""))
                last_report = now

    def save_record(self):
        if self.record and self.rec_t:
            f = np.array(self.rec_f).reshape(-1, 2)
            np.savez(self.record, t=np.array(self.rec_t), qpos=np.array(self.rec_q), spawn=np.array(self.spawn),
                     layout=np.array(self.layout), wall_f=f[:, 0], wall_f_mean=f[:, 1])

    # ------------------------------------------------------------------ outputs
    def publish_clock(self, t):
        self.pub_clock.publish(Clock(clock=stamp(t)))

    def publish_joints(self, t):
        q, v = self.sim.joints()
        m = JointState()
        m.header.stamp = stamp(t)
        m.name = JOINT_NAMES
        m.position = q.tolist()
        m.velocity = v.tolist()
        self.pub_js.publish(m)

    def estimated_attitude(self, t, gyro, acc):
        """Orientation (w, x, y, z): roll and pitch from the runner's gravity filter, yaw from the gyro integrated about the
        filtered up direction."""
        dt = 0.01 if self.imu_t is None else max(1e-4, t - self.imu_t)
        self.imu_t = t
        self.gravity.update(gyro, acc * (1000.0 / 9.80665), dt)    # the filter takes mg, as the servo board reports it
        if self.gravity.g is None:
            return np.array([1.0, 0.0, 0.0, 0.0])
        d = self.gravity.g                                          # gravity's direction in the body frame (down)
        self.yaw_est += float(np.dot(gyro, -d)) * dt
        pitch = math.asin(max(-1.0, min(1.0, float(d[0]))))
        roll = math.atan2(-float(d[1]), -float(d[2]))
        cr, sr, cp, sp = math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2)
        cy, sy = math.cos(self.yaw_est / 2), math.sin(self.yaw_est / 2)
        return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                         cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])

    def publish_imu(self, t):
        quat, gyro, acc = self.sim.imu()
        if self.imu_filter:
            gyro = gyro + self.gyro_bias + self.gyro_noise * self.imu_rng.standard_normal(3)
            quat = self.estimated_attitude(t, gyro, acc)
        m = Imu()
        m.header.stamp, m.header.frame_id = stamp(t), "imu_link"
        m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z = (float(v) for v in quat)
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (float(v) for v in gyro)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = (float(v) for v in acc)
        self.pub_imu.publish(m)

    def publish_scan(self, t):
        r = self.sim.scan()
        m = LaserScan()
        m.header.stamp, m.header.frame_id = stamp(t), "lidar_link"
        n = len(r)
        m.angle_min, m.angle_increment = 0.0, 2 * math.pi / n
        m.angle_max = m.angle_min + (n - 1) * m.angle_increment
        m.scan_time, m.time_increment = 0.1, 0.1 / n
        m.range_min, m.range_max = float(self.sim.range[0]), float(self.sim.range[1])
        m.ranges = [float(x) for x in r]
        self.pub_scan.publish(m)

    def publish_truth(self, t):
        pos, quat = self.sim.base_pose()
        lin, ang = self.sim.base_velocity()
        m = Odometry()
        m.header.stamp, m.header.frame_id, m.child_frame_id = stamp(t), "odom", "base_link"
        m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = (float(v) for v in pos)
        m.pose.pose.orientation.w, m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z = (
            float(v) for v in quat)
        R = self.sim.d.xmat[self.sim.base].reshape(3, 3)
        lb, ab = R.T @ lin, R.T @ ang                       # twist in the body frame, as nav_msgs expects
        m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z = (float(v) for v in lb)
        m.twist.twist.angular.x, m.twist.twist.angular.y, m.twist.twist.angular.z = (float(v) for v in ab)
        self.pub_gt.publish(m)
        if self.gt_tf:
            tr = TransformStamped()
            tr.header = m.header
            tr.child_frame_id = "base_link"
            tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = (float(v) for v in pos)
            tr.transform.rotation = m.pose.pose.orientation
            self.tf.sendTransform(tr)


def main():
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_record()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
