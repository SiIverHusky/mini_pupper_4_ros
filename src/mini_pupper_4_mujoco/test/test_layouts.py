# SPDX-License-Identifier: Apache-2.0
"""Host checks of the layouts and the wall-contact force (no ROS): pytest, or run the file.

    python test/test_layouts.py [WALKER_POLICY_DIR]

With a walker policy folder the robot is also walked into a wall by the RL walker; without one only the scripted
push is used.
"""
import math
import sys
import time

import numpy as np

from mini_pupper_4_mujoco import course
from mini_pupper_4_mujoco.sim import Sim

FLAT = ("maze_walls", "u_maze", "grid35", "grid30")


def test_tables():
    assert list(course.LAYOUTS) == ["maze", "maze_walls", "maze_steps", "maze_stairs", "maze_stairs3", "maze_pillar_a",
                                    "maze_pillar_b", "maze_pillar_c", "u_maze", "grid35", "grid30"]
    assert all(course.LAYOUTS[n].starts is course.STARTS for n in ("maze", "maze_walls", "maze_steps"))
    for name in ("u_maze", "grid35", "grid30"):
        L = course.LAYOUTS[name]
        for r in L.walls.values():
            assert all(abs(v) <= 1.4 for v in r), (name, r)
            assert min(abs(r[1] - r[0]), abs(r[3] - r[2])) == course.WALL_T or abs(
                min(abs(r[1] - r[0]), abs(r[3] - r[2])) - course.WALL_T) < 1e-9, (name, r)
        for s, (x, y, yaw) in L.starts.items():       # every start's body is clear of the walls
            assert course.body_clearance(L.walls, x, y, yaw) >= 0.035, (name, s)
        for t, (x, y, r, yaw) in L.targets.items():   # a target's centre is a passage's centre line
            sp = course.free_span(L.walls, x, y)
            assert min(sp[0] + sp[1], sp[2] + sp[3]) == L.passage or abs(
                min(sp[0] + sp[1], sp[2] + sp[3]) - L.passage) < 1e-6, (name, t, sp)
        for s, t in L.pairs:
            assert s in L.starts and t in L.targets, (name, s, t)
            assert math.hypot(L.starts[s][0] - L.targets[t][0], L.starts[s][1] - L.targets[t][1]) > L.targets[t][2]


def test_unknown_names():
    for call in (lambda: course.get_layout("nope"), lambda: course.get_start("u_maze", "left_top"),
                 lambda: Sim(layout="nope")):
        try:
            call()
        except KeyError as e:
            assert "known" in str(e) or "it has" in str(e)
        else:
            raise AssertionError("no error")


def test_models():
    """Each flat layout compiles to the floor plus its wall table, in the lidar's group, and the lidar sees the walls."""
    for name in FLAT:
        sim = Sim(layout=name, lidar_noise=0.0, lidar_range=(0.02, 8.0))
        L, m = sim.layout, sim.m
        world = [i for i in range(m.ngeom) if m.geom_bodyid[i] == 0]
        assert len(world) == 1 + len(L.walls), name
        for wall, (x0, x1, y0, y1) in L.walls.items():
            g = m.geom(wall)
            assert g.group[0] == course.GROUP and g.contype[0] == course.CONTYPE and g.conaffinity[0] == course.CONAFFINITY
            assert np.allclose(g.pos, [(x0 + x1) / 2, (y0 + y1) / 2, course.WALL_H / 2], atol=1e-12)
            assert np.allclose(g.size, [abs(x1 - x0) / 2, abs(y1 - y0) / 2, course.WALL_H / 2], atol=1e-12)
        for start, (x, y, yaw) in L.starts.items():   # the beam along the lidar's -x... every beam ends on a wall
            sim.reset(x, y, yaw)
            r = sim.scan()
            assert np.isfinite(r).all() and r.max() < 2.0, (name, start, r.max())


def _settle(sim, seconds):
    sim.take_wall_force()
    sim.step(int(seconds * 1000))
    return sim.take_wall_force()


def test_wall_force_push():
    """Standing clear: zero. Pushed (2 m/s) nose-first at the wall 0.08 m ahead: a force."""
    sim = Sim(layout="u_maze")
    sim.reset(*sim.layout.starts["centre_wall"])
    clear = _settle(sim, 1.0)
    assert clear == (0.0, 0.0), clear
    sim.push(2.0, 0.0)
    hit = _settle(sim, 0.5)
    assert hit[0] > 1.0, hit
    sim.reset(*sim.layout.starts["down"])
    assert _settle(sim, 1.0) == (0.0, 0.0)
    flat = Sim(with_course=False)
    assert _settle(flat, 0.2) == (0.0, 0.0)
    return clear, hit


def walk_into_wall(policy_dir, seconds=8.0):
    """The RL walker, commanded 0.12 m/s forward from the "centre_wall" start: (largest, mean) wall force per second."""
    from mini_pupper_4_rl_walker.walker import Walker
    sim = Sim(layout="u_maze")
    w = Walker(policy_dir)
    x, y, yaw = sim.layout.starts["centre_wall"]
    sim.reset(x, y, yaw, servo_targets=w.to_servo(w.stand_targets()))
    out = []
    for k in range(int(seconds * 50)):
        up = sim.d.site_xmat[sim.imu_site].reshape(3, 3)[2]
        if w.latest is None:
            w.push_joints(sim.joints()[0])
        cmd = (0.0, 0.0, 0.0) if k < 50 else (0.12, 0.0, 0.0)
        sim.set_joint_targets(w.step(sim.d.sensordata[sim.gyro:sim.gyro + 3], -up, cmd))
        for i in range(20):
            sim.step()
            if i % 5 == 4:
                w.push_joints(sim.joints()[0])
        if k % 50 == 49:
            out.append(sim.take_wall_force() + (float(sim.d.qpos[0]),))
    return out


if __name__ == "__main__":
    test_tables()
    test_unknown_names()
    test_models()
    clear, hit = test_wall_force_push()
    print(f"tables, unknown names, models: ok. Wall force standing clear {clear}, after a 2 m/s push at the wall "
          f"(largest, mean over 0.5 s) {hit[0]:.1f} N, {hit[1]:.2f} N")
    sim = Sim()
    t0 = time.perf_counter()
    sim.step(5000)
    print(f"5 s of physics in the maze with the wall-force bookkeeping: {time.perf_counter() - t0:.2f} s")
    if len(sys.argv) > 1:
        for s, (fmax, fmean, x) in enumerate(walk_into_wall(sys.argv[1])):
            print(f"walker into the centre wall, second {s + 1}: largest {fmax:6.2f} N, mean {fmean:5.2f} N, x {x:.3f}")
