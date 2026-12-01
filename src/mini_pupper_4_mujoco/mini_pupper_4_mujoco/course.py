# SPDX-License-Identifier: Apache-2.0
"""The maze (the workshop's obstacle course) as MuJoCo shapes.

Measured from the course mesh ``mini_pupper_4_gazebo/meshes/obstacle_course_c.stl`` (millimetres, z up). The mesh is
placed in the world as the Gazebo world ``maze.sdf`` places it: world x = x/1000 - 0.725, world y = y/1000 + 0.35,
so the course is centred on the origin. The mesh's 20 mm base plate is the floor here (world z = (z - 20)/1000), so
the floor is at z = 0.

In mesh coordinates (mm):

    walls      250 mm high: the outer frame and two wall sections (x 350-550 from the lower edge,
               x 900-1100 from the upper edge)
    ridge      a triangular prism across the upper passage, x 350-550, peak 55 mm at x 450
    mound      a spherical cap 32.4 mm high, 146.7 mm base radius, centred at (723.7, -293.4)
    steps      four 15 mm risers at x 900, 966.7, 1033.3, 1100 across the lower passage
    platform   60 mm high, x 1100-1450, the whole depth: the goal
"""
import mujoco
import numpy as np

OFFSET = (-0.725, 0.35)
WALL_H = 0.250
GROUP = 5                 # the course's geom group: the simulated lidar sees this group only
CONTYPE, CONAFFINITY = 2, 1
RGBA = {"wall": [0.55, 0.72, 0.55, 1], "obstacle": [0.85, 0.68, 0.18, 1], "goal": [0.35, 0.75, 0.40, 1]}

GOAL_XY = (0.55, 0.0)     # the centre of the platform in the world (the exit marker in maze.sdf)
PLATFORM_X0 = (1100 / 1000) + OFFSET[0]
PLATFORM_Z = 0.060


def w(x_mm, y_mm):
    """Mesh coordinates (mm) -> world (m)."""
    return x_mm / 1000 + OFFSET[0], y_mm / 1000 + OFFSET[1]


def _box(body, name, x0, x1, y0, y1, z0, z1, kind):
    (ax, ay), (bx, by) = w(x0, y0), w(x1, y1)
    body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX,
                  size=[abs(bx - ax) / 2, abs(by - ay) / 2, (z1 - z0) / 2],
                  pos=[(ax + bx) / 2, (ay + by) / 2, (z0 + z1) / 2],
                  contype=CONTYPE, conaffinity=CONAFFINITY, group=GROUP, rgba=RGBA[kind])


def add_course(spec: mujoco.MjSpec, steps: bool = True) -> None:
    wb = spec.worldbody
    walls = {   # mm, the mesh's wall rectangles; the inner wall sections are solid (their hollow insides are unreachable)
        "wall_left": (-25, 0, -725, 25), "wall_right": (1450, 1475, -725, 25),
        "wall_top": (-25, 1475, 0, 25), "wall_bottom": (-25, 1475, -725, -700),
        "notch_lower": (350, 550, -725, -350), "notch_upper": (900, 1100, -350, 25),
    }
    for name, (x0, x1, y0, y1) in walls.items():
        _box(wb, name, x0, x1, y0, y1, 0.0, WALL_H, "wall")
    # Ridge: a prism across the upper passage (mesh y 0 to -350).
    verts = []
    for y in (-350, 0):
        for x, z in ((350, 0.0), (550, 0.0), (450, 0.055)):
            verts.append([*w(x, y), z])
    spec.add_mesh(name="ridge", uservert=np.array(verts, dtype=float).ravel().tolist())
    wb.add_geom(name="ridge", type=mujoco.mjtGeom.mjGEOM_MESH, meshname="ridge", contype=CONTYPE,
                conaffinity=CONAFFINITY, group=GROUP, rgba=RGBA["obstacle"])
    # Mound: a spherical cap fitted to the mesh's vertices.
    h, a = 0.0324, 0.1467
    R = (a * a + h * h) / (2 * h)
    cx, cy = w(723.7, -293.4)
    wb.add_geom(name="mound", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[R, 0, 0], pos=[cx, cy, h - R],
                contype=CONTYPE, conaffinity=CONAFFINITY, group=GROUP, rgba=RGBA["obstacle"])
    # Steps. steps=False leaves a gap in front of the platform instead, for tests.
    if steps:
        for i, (x0, x1) in enumerate(((900, 966.7), (966.7, 1033.3), (1033.3, 1100))):
            _box(wb, f"step_{i + 1}", x0, x1, -700, -350, 0.0, 0.015 * (i + 1), "obstacle")
    _box(wb, "platform", 1100, 1450, -700, 0, 0.0, PLATFORM_Z, "goal")


def add_floor(spec: mujoco.MjSpec) -> None:
    spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05], contype=CONTYPE,
                            conaffinity=CONAFFINITY, group=GROUP, rgba=[0.80, 0.82, 0.84, 1])


# Start poses (x, y, yaw) in the world. Yaw 0 faces +x, towards the goal.
# A start in the open must leave room to turn in place: the padded footprint sweeps a 0.15 m radius, so the body
# centre needs at least 0.16 m to every wall.
STARTS = {
    "left_top": (-0.55, 0.19, 0.0),
    "left_bottom": (-0.55, -0.19, 0.0),
    "left_bottom_north": (-0.55, -0.19, 1.5708),   # faces the way out of the start area, so no turn in place first
    "maze_launch": (-0.55, 0.0, 0.0),              # the spawn point of mini_pupper_4_navigation's Gazebo maze.launch.py
    # Starts touching a wall, for testing recovery: the footprint box (x -0.11..0.12, y +-0.07) is 5 mm from a wall,
    # on flat floor.
    "wall_nose": (-0.50, -0.19, 0.0),          # nose to the lower wall section's left face (x -0.375), in the start area
    "wall_side": (-0.65, 0.0, 1.5708),         # left side against the left outer wall (x -0.725), facing north
    "wall_mid": (-0.10, -0.15, -1.5708),       # right side against the lower wall section's right face (x -0.175),
                                               # facing south
    "wall_lower": (0.0, -0.275, 0.0),          # right side against the bottom wall (y -0.35), facing the steps
}


def on_goal(x: float, y: float, z_base: float) -> bool:
    """True when the body is over the platform and standing on it."""
    return x > PLATFORM_X0 + 0.05 and -0.35 < y < 0.35 and z_base > PLATFORM_Z + 0.03
