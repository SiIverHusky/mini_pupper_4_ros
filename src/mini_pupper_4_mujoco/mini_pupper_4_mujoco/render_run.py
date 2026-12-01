# SPDX-License-Identifier: Apache-2.0
"""Render a recorded maze run (the bridge's ``record`` .npz) to an MP4: the whole maze from above on the left, a
camera following the robot on the right, and a bar along the bottom for the elapsed simulated time. Needs MuJoCo
rendering (MUJOCO_GL=egl on a machine with a GPU, or osmesa) and ffmpeg. Does not use ROS.

    python3 -m mini_pupper_4_mujoco.render_run RUN.npz OUT.mp4 [--speed 1.0] [--title TEXT]
"""
import argparse
import subprocess

import mujoco
import numpy as np

from .sim import Sim

W, H = 640, 480


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("npz")
    ap.add_argument("out")
    ap.add_argument("--speed", type=float, default=1.0, help="playback speed (2 = twice as fast)")
    ap.add_argument("--title", default="", help="text in the top-left corner (default: maze)")
    a = ap.parse_args()
    rec = np.load(a.npz)
    t, qpos = rec["t"], rec["qpos"]
    sim = Sim(with_course=True)
    m, d = sim.m, sim.d
    m.vis.global_.offwidth, m.vis.global_.offheight = W, H
    ren = mujoco.Renderer(m, H, W)
    top = mujoco.MjvCamera()
    top.lookat[:] = [0.0, 0.0, 0.0]
    top.distance, top.azimuth, top.elevation = 1.75, 90, -89.9
    chase = mujoco.MjvCamera()
    chase.distance, chase.azimuth, chase.elevation = 0.7, 135, -60
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 1
    opt.geomgroup[4] = 0                     # hide the robot's collision shapes, show its visual meshes
    fps = 30
    frame_dt = a.speed / fps
    ff = subprocess.Popen(["ffmpeg", "-nostdin", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                           "-s", f"{2 * W}x{H}", "-r", str(fps), "-i", "-", "-vf",
                           "drawtext=text='%s':x=10:y=10:fontsize=20:fontcolor=white:box=1:boxcolor=black@0.5" %
                           (a.title.replace(":", r"\:") or "maze"),
                           "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "23", a.out], stdin=subprocess.PIPE)
    k = 0
    tt = t[0]
    while tt <= t[-1]:
        while k + 1 < len(t) and t[k + 1] <= tt:
            k += 1
        d.qpos[:] = qpos[k]
        mujoco.mj_forward(m, d)
        ren.update_scene(d, top, opt)
        left = ren.render().copy()
        chase.lookat[:] = d.xpos[sim.base]
        ren.update_scene(d, chase, opt)
        right = ren.render().copy()
        frame = np.concatenate([left, right], 1)
        # Elapsed simulated time as a bar along the bottom.
        frac = (tt - t[0]) / max(1e-9, t[-1] - t[0])
        frame[-6:, :int(frac * 2 * W)] = (255, 200, 0)
        ff.stdin.write(frame.tobytes())
        tt += frame_dt
    ff.stdin.close()
    ff.wait()
    print(a.out, f"{t[-1] - t[0]:.1f} s simulated, {len(t)} samples")


if __name__ == "__main__":
    main()
