# SPDX-License-Identifier: Apache-2.0
"""Mini Pupper 4 SKU2 in MuJoCo, as the robot's servo board sees it. This module does not use ROS.

The robot model, the MD-300 servo model (the fits the RL walker was trained and evaluated with), the servo-chain
delay and the knee rod come from ``mp4_sim`` (mini_pupper_4_sim). They are built the same way as in ``play.py`` of
the Mini Pupper RL tutorial. Targets are joint angles in the URDF convention (the URDF and the MuJoCo model share
frames, joint origins and axes). The knee servo's target is computed through the rod:
knee_drive = c_thigh * thigh + c_calf * calf (``tendon_coefs`` in the calibration contract).

``getup_contacts`` (default on) applies the contact settings the get-up policy was trained with
(``mp4_sim.envs.contact``): collisions between the legs and between the legs and the hip housings, none between the
thighs and the base (the joint limits keep them apart), and stiffer contacts for everything but the feet. Without them
a fallen robot's legs pass through each other and the body sinks into the floor. The feet keep their own contacts, so
walking is unchanged.

``reset_fallen`` places the robot lying, for testing the get-up: the get-up evaluation's fixed starts (``left``: roll
+90 degrees, ``right``: roll -90, ``back``: roll 180, ``nose``: pitch +75, nose down) at the stand's joint angles,
raised until nothing penetrates the floor by more than 2 mm; and ``midfall``: rolled 55 degrees to the left and still
rolling at 4 rad/s about the feet. A nose-up start is not offered: at the stand's joint angles it tips back onto its
feet or its back within a second. ``push`` adds a horizontal velocity to the base, in the body's yaw frame.

``layout`` chooses the course (``course.LAYOUTS``): ``maze`` (the default) or a flat layout of walls only.
Wall contact: ``wall_force()`` is the total normal force (N) between the robot and the layout's walls now;
``take_wall_force()`` is its (largest, mean) over the physics steps since the last call. The walls cannot move, so
this force measures how hard the robot pushes a wall.
"""
from __future__ import annotations

import math

import mujoco
import numpy as np
from mp4_sim import paths
from mp4_sim.actuators import bank, choice, fits
from mp4_sim.calibration import Contract
from mp4_sim.envs import contact
from mp4_sim.robot import model as robot_model

from . import course

LEGS = ("FR", "FL", "RR", "RL")
URDF_LEG = {"FR": "front_right", "FL": "front_left", "RR": "back_right", "RL": "back_left"}
URDF_JOINT = {"hip": "hip_joint", "thigh": "leg_upper_joint", "calf": "leg_lower_joint"}
JOINT_NAMES = [f"{URDF_LEG[g]}_{URDF_JOINT[j]}" for g in LEGS for j in ("hip", "thigh", "calf")]
MOTORS = {"abd": "md300_id_1_m6.json", "hip": "md300_id_2_m6.json", "knee": "md300_id_3_m6.json"}
# (roll, pitch) in degrees; with the heading, R = Rz(yaw) Ry(pitch) Rx(roll), as in the get-up task
FALLEN_POSES = {"left": (90.0, 0.0), "right": (-90.0, 0.0), "back": (180.0, 0.0), "nose": (0.0, 75.0),
                "midfall": (55.0, 0.0)}
MIDFALL_OMEGA = 4.0         # rad/s about the body's x axis at "midfall" (the task's mid-fall range: 2-6 rad/s)
MIDFALL_R = 0.0747          # m: the stand height, the radius of the turn about the feet
SPAWN_Z = 0.08              # m: the base's start height (the task's range: 0.06-0.10), then raised out of the floor
OVERLAP_M = 0.002           # m: a start penetrating the floor more than this is raised by the penetration + 2 mm


class Sim:
    def __init__(self, with_course: bool = True, steps: bool = True, delay_ms: int = 13,
                 lidar_xyz=(0.0434, 0.0, 0.045), lidar_yaw: float = -math.pi / 2, lidar_beams: int = 450,
                 lidar_range=(0.02, 8.0), lidar_noise: float = 0.01, seed: int = 0, getup_contacts: bool = True,
                 layout: str = "maze"):
        motors = bank.load_models({role: paths.ACTUATOR_PARAMS / "md300" / f for role, f in MOTORS.items()})
        for motor in motors.values():
            choice.apply_md300_firmware(motor.actuator, choice.MD300_FIRMWARE)
        spec = robot_model.get_spec(strip_visuals=False, self_collision=True, limits=True, foot_solref=(0.01, 1.0))
        self.getup_contacts = bool(getup_contacts)
        if self.getup_contacts:     # on the robot alone, before the floor and the maze are added
            contact.getup_collisions(spec, thigh_base=False)
            contact.stiff_contacts(spec, contact.CONTACT_SOLREF)
        bank.add_servos(spec, motors)
        course.add_floor(spec)
        self.layout = course.get_layout(layout)
        if with_course:
            course.add_layout(spec, layout, steps=steps)
        spec.worldbody.add_light(pos=[0, 0, 3], dir=[0, 0, -1], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
        self.m = spec.compile()
        self.m.opt.timestep = fits.PHYSICS_DT
        self.m.opt.iterations, self.m.opt.ls_iterations = 10, 20
        self.d = mujoco.MjData(self.m)
        self.bank = bank.BamServoBank(self.m, self.d, motors, extra_lag_steps=delay_ms)
        self.c = Contract.load()
        coefs = self.c.meta["tendon_coefs"]
        self.knee = np.array([[coefs[g][f"{g}_thigh"], coefs[g][f"{g}_calf"]] for g in LEGS])
        self.qadr = np.array([self.m.joint(f"{g}_{j}").qposadr[0] for g in LEGS for j in ("hip", "thigh", "calf")])
        self.vadr = np.array([self.m.joint(f"{g}_{j}").dofadr[0] for g in LEGS for j in ("hip", "thigh", "calf")])
        self.stand_targets = np.asarray(self.c.stand_rel_rad, dtype=float)     # servo space: hip, thigh, knee drive
        self.gyro = self.m.sensor("imu_ang_vel").adr[0]
        self.acc = self.m.sensor("imu_lin_acc").adr[0]
        self.imu_site = self.m.site("imu").id
        self.base = self.m.body("base").id
        # Wall contact: which geoms are the layout's walls, which are the robot's.
        self.is_wall = np.zeros(self.m.ngeom, dtype=bool)
        if with_course:
            self.is_wall[[self.m.geom(name).id for name in self.layout.walls]] = True
        self.is_robot = self.m.geom_bodyid != 0
        self.has_walls = bool(self.is_wall.any())
        self._cf = np.zeros(6)
        self._wall_max, self._wall_sum, self._wall_n = 0.0, 0.0, 0
        self.rng = np.random.default_rng(seed)
        # Lidar beams in the lidar frame, counter-clockwise from its x axis, as the LD06 driver publishes them.
        self.lidar_xyz, self.lidar_yaw = np.asarray(lidar_xyz, float), float(lidar_yaw)
        self.n_beams, self.range, self.noise = int(lidar_beams), lidar_range, float(lidar_noise)
        ang = np.arange(self.n_beams) * 2 * np.pi / self.n_beams
        self.beam_dirs = np.stack([np.cos(ang), np.sin(ang), np.zeros_like(ang)], 1)
        self.geomgroup = np.zeros(6, dtype=np.uint8)
        self.geomgroup[course.GROUP] = 1
        self.t = 0.0
        if layout == "maze":
            self.reset()
        else:                       # reset()'s default spot is in the maze's start area: another layout may have a wall there
            self.reset(*next(iter(self.layout.starts.values())))

    # ------------------------------------------------------------------ state
    def reset(self, x=-0.55, y=0.0, yaw=0.0, servo_targets=None):
        """Place the robot standing at (x, y, yaw). ``servo_targets`` is the pose in servo space; default: the stand."""
        mujoco.mj_resetData(self.m, self.d)
        target = (self.stand_targets if servo_targets is None else np.asarray(servo_targets, float)).reshape(4, 3)
        q = target.copy()
        q[:, 2] = (target[:, 2] - self.knee[:, 0] * target[:, 1]) / self.knee[:, 1]
        self.d.qpos[:3] = x, y, robot_model.init_base_z()
        self.d.qpos[3:7] = math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)
        self.d.qpos[self.qadr] = q.ravel()
        mujoco.mj_forward(self.m, self.d)
        self.bank.reset()
        self.bank.set_targets(target.ravel())
        self.t = 0.0
        self._wall_max, self._wall_sum, self._wall_n = 0.0, 0.0, 0

    def reset_fallen(self, pose: str, x=-0.55, y=0.0, yaw=0.0):
        """Place the robot lying in ``pose`` (FALLEN_POSES) at (x, y), heading ``yaw``, the joints at the calibrated
        stand, at rest. Returns the base height it was placed at."""
        roll, pitch = (math.radians(v) for v in FALLEN_POSES[pose])
        self.reset(x, y, 0.0)
        qr = np.array([math.cos(roll / 2), math.sin(roll / 2), 0, 0])
        qp = np.array([math.cos(pitch / 2), 0, math.sin(pitch / 2), 0])
        qy = np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])
        q, tmp = np.zeros(4), np.zeros(4)
        mujoco.mju_mulQuat(tmp, qp, qr)
        mujoco.mju_mulQuat(q, qy, tmp)
        mid = pose == "midfall"
        z = 0.03 if mid else SPAWN_Z
        for _ in range(12):
            self.d.qpos[:3] = x, y, z
            self.d.qpos[3:7] = q
            self.d.qvel[:] = 0
            mujoco.mj_forward(self.m, self.d)
            n = self.d.ncon
            body = self.m.geom_bodyid[self.d.contact.geom[:n]]
            world = (body[:, 0] == 0) != (body[:, 1] == 0)        # the robot against the world
            pen = float(max(0.0, -self.d.contact.dist[:n][world].min())) if world.any() else 0.0
            if pen <= (0.0 if mid else OVERLAP_M) and not (mid and world.any()):
                break
            z += pen + 0.002
        if mid:                     # rolling about the feet: angular velocity (body frame in qvel), the base's speed
            R = self.d.xmat[self.base].reshape(3, 3).copy()
            w = R @ np.array([MIDFALL_OMEGA, 0.0, 0.0])
            self.d.qvel[3:6] = R.T @ w
            self.d.qvel[0:3] = np.cross(w, R @ np.array([0.0, 0.0, MIDFALL_R]))
            mujoco.mj_forward(self.m, self.d)
        self.bank.reset()
        self.bank.set_targets(self.stand_targets)
        return z

    def push(self, dvx: float, dvy: float):
        """Add (dvx, dvy) m/s, in the body's yaw frame (x forward, y left), to the base's velocity."""
        R = self.d.xmat[self.base].reshape(3, 3)
        yaw = math.atan2(R[1, 0], R[0, 0])
        c, s = math.cos(yaw), math.sin(yaw)
        self.d.qvel[0] += c * dvx - s * dvy
        self.d.qvel[1] += s * dvx + c * dvy

    def set_joint_targets(self, q12):
        """Joint angles in the order of JOINT_NAMES (per leg: hip, upper, lower) -> servo targets through the rod."""
        q = np.asarray(q12, dtype=float).reshape(4, 3)
        tgt = q.copy()
        tgt[:, 2] = self.knee[:, 0] * q[:, 1] + self.knee[:, 1] * q[:, 2]
        self.bank.set_targets(tgt.ravel())

    def step(self, n: int = 1):
        for _ in range(n):
            self.bank.update()
            mujoco.mj_step(self.m, self.d)
            f = self.wall_force()
            self._wall_sum += f
            self._wall_n += 1
            if f > self._wall_max:
                self._wall_max = f
        self.t = float(self.d.time)

    # ------------------------------------------------------------------ wall contact
    def wall_force(self) -> float:
        """The total normal contact force (N) between the robot's geoms and the layout's wall geoms, for the contacts
        and constraint forces of the last physics step (0 with no walls or no contact)."""
        n = self.d.ncon
        if n == 0 or not self.has_walls:
            return 0.0
        g = self.d.contact.geom[:n]
        a, b = g[:, 0], g[:, 1]
        hit = np.flatnonzero((self.is_wall[a] & self.is_robot[b]) | (self.is_wall[b] & self.is_robot[a]))
        total = 0.0
        for i in hit:
            mujoco.mj_contactForce(self.m, self.d, int(i), self._cf)
            total += abs(float(self._cf[0]))
        return total

    def take_wall_force(self):
        """(largest, mean) of ``wall_force`` over the physics steps since the last call (0, 0 with none), then start again."""
        out = (self._wall_max, self._wall_sum / self._wall_n if self._wall_n else 0.0)
        self._wall_max, self._wall_sum, self._wall_n = 0.0, 0.0, 0
        return out

    # ------------------------------------------------------------------ sensors
    def joints(self):
        return self.d.qpos[self.qadr].copy(), self.d.qvel[self.vadr].copy()

    def imu(self):
        """Orientation of the IMU site in the world (quaternion w, x, y, z), gyro (rad/s) and accelerometer (m/s^2)
        in the body frame."""
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, self.d.site_xmat[self.imu_site])
        return quat, self.d.sensordata[self.gyro:self.gyro + 3].copy(), self.d.sensordata[self.acc:self.acc + 3].copy()

    def base_pose(self):
        return self.d.xpos[self.base].copy(), self.d.xquat[self.base].copy()

    def base_velocity(self):
        """Linear and angular velocity of the base, in the world frame."""
        return self.d.qvel[0:3].copy(), self.d.qvel[3:6].copy()

    def lidar_pose(self):
        R = self.d.xmat[self.base].reshape(3, 3)
        cy, sy = math.cos(self.lidar_yaw), math.sin(self.lidar_yaw)
        Rl = R @ np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
        return self.d.xpos[self.base] + R @ self.lidar_xyz, Rl

    def scan(self):
        """Ranges (m) for the beams; inf where nothing is hit within range."""
        p, Rl = self.lidar_pose()
        vec = (self.beam_dirs @ Rl.T).ravel()
        dist = np.zeros(self.n_beams)
        geomid = np.zeros(self.n_beams, dtype=np.int32)
        mujoco.mj_multiRay(self.m, self.d, p, vec, self.geomgroup, 1, -1, geomid, dist, None, self.n_beams,
                           self.range[1])
        r = dist.copy()
        hit = (geomid >= 0) & (r >= 0)
        r[hit] += self.rng.normal(0, self.noise, hit.sum())
        r[~hit | (r < self.range[0]) | (r > self.range[1])] = np.inf
        return r

    def fallen(self):
        R = self.d.xmat[self.base].reshape(3, 3)
        return R[2, 2] < math.cos(math.radians(60)) or self.d.xpos[self.base][2] < 0.03
