# SPDX-License-Identifier: Apache-2.0
"""Check that this workspace's simulator and RL walker reproduce ``play.py`` of the Mini Pupper RL tutorial
(https://github.com/ugsfume/mini-pupper-rl-tutorial) on the same commands. Does not use ROS.

    python3 parity_play.py PLAY_DIR POLICY_DIR

PLAY_DIR is the folder that holds ``play.py``; POLICY_DIR is a walker policy folder, for example
``mini_pupper_4_policies/policies/walker``. Both simulations start at the stand on a flat floor with a 13 ms servo
delay and walk the same command sequence for 8 s. The script prints the largest difference in the base position and
in the joint angles, and exits with 0 when both are below 1e-6 (they should agree to rounding).
"""
import sys

import mujoco
import numpy as np

sys.path.insert(0, sys.argv[1])
import play  # noqa: E402
from mini_pupper_4_mujoco.sim import Sim  # noqa: E402
from mini_pupper_4_rl_walker.walker import Walker  # noqa: E402

policy = sys.argv[2]
ref = play.Robot(policy, simple=True)
sim = Sim(with_course=False)
w = Walker(policy)
sim.reset(0.0, 0.0, 0.0, servo_targets=w.to_servo(w.stand_targets()))
cmds = [(0.0, 0, 0)] * 25 + [(0.10, 0, 0)] * 150 + [(0.0, 0, 0.5)] * 100 + [(0.05, 0.05, 0)] * 125
dpos, dq = 0.0, 0.0
for cmd in cmds:
    ref.command[:] = cmd
    ref.step()
    up = sim.d.site_xmat[sim.imu_site].reshape(3, 3)[2]
    if w.latest is None:
        w.push_joints(sim.joints()[0])
    q = w.step(sim.d.sensordata[sim.gyro:sim.gyro + 3], -up, cmd)
    sim.set_joint_targets(q)
    for i in range(20):
        sim.step()
        if i % 5 == 4:
            w.push_joints(sim.joints()[0])
    dpos = max(dpos, float(np.abs(ref.d.qpos[:3] - sim.d.qpos[:3]).max()))
    dq = max(dq, float(np.abs(ref.d.qpos[ref.qadr] - sim.d.qpos[sim.qadr]).max()))
print(f"after {len(cmds) * 0.02:.1f} s: ref base {ref.d.qpos[:3].round(3)}, ours {sim.d.qpos[:3].round(3)}")
print(f"max |base pos diff| {dpos:.2e} m, max |joint diff| {dq:.2e} rad")
sys.exit(0 if dpos < 1e-6 and dq < 1e-6 else 1)
