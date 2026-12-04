# SPDX-License-Identifier: Apache-2.0
"""The maze (the workshop's obstacle course) as MuJoCo shapes, and flat layouts made of walls only.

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

Layouts (``LAYOUTS``, ``get_layout``, ``add_layout``): ``maze`` is the course above; ``maze_steps`` is the maze without
the ridge and the mound (walls, steps, platform), with a goal at the platform's far end; ``maze_stairs`` is the same
with a staircase of four 50 mm treads and risers of 20, 10, 10 and 10 mm (then the platform's 10 mm edge), and
``maze_stairs3`` with a 30 mm first riser (a step the RL walker should fail); both stand in a room (1 m high walls about
1.5 m away), as a real course does. ``maze_pillar_a``, ``_b`` and ``_c`` are ``maze_stairs`` with one 50 mm pillar in
the passages. The others are flat floors with 250 mm high, 25 mm thick walls and nothing else: ``maze_walls`` (the
maze's walls only), ``u_maze`` (a U of two 0.35 m arms), ``grid35`` and ``grid30`` (small mazes on a grid of 0.35 m and
0.30 m cells).
A layout's walls are rectangles in world metres (x0, x1, y0, y1); its starts are (x, y, yaw); its targets are
(x, y, radius, yaw), yaw None meaning "the direction of travel from the start".
"""
import math
from dataclasses import dataclass, field

import mujoco
import numpy as np

OFFSET = (-0.725, 0.35)
WALL_H = 0.250
GROUP = 5                 # the course's geom group: the simulated lidar sees this group only
CONTYPE, CONAFFINITY = 2, 1
# Colours for videos only (the simulated lidar sees shapes, not colours): walls, the ridge, mound and steps, the platform.
RGBA = {"wall": [0.42, 0.60, 0.88, 1], "obstacle": [0.90, 0.42, 0.16, 1], "goal": [0.30, 0.68, 0.36, 1]}
FLOOR_TILE = 0.10         # m: the floor's checker squares, for judging distance and speed in a video

GOAL_XY = (0.55, 0.0)     # the centre of the platform in the world (the exit marker in maze.sdf)
PLATFORM_X0 = (1100 / 1000) + OFFSET[0]
PLATFORM_Z = 0.060


def add_materials(spec: mujoco.MjSpec) -> None:
    """Matte materials named after ``RGBA``'s kinds (once per spec): plain colours that stay readable from any camera."""
    for kind, rgba in RGBA.items():
        if spec.material(kind) is None:
            spec.add_material(name=kind, rgba=rgba, specular=0.1, shininess=0.1, reflectance=0.0)


def w(x_mm, y_mm):
    """Mesh coordinates (mm) -> world (m)."""
    return x_mm / 1000 + OFFSET[0], y_mm / 1000 + OFFSET[1]


def _box(body, name, x0, x1, y0, y1, z0, z1, kind):
    (ax, ay), (bx, by) = w(x0, y0), w(x1, y1)
    body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX,
                  size=[abs(bx - ax) / 2, abs(by - ay) / 2, (z1 - z0) / 2],
                  pos=[(ax + bx) / 2, (ay + by) / 2, (z0 + z1) / 2],
                  contype=CONTYPE, conaffinity=CONAFFINITY, group=GROUP, material=kind)


def maze_walls_mm() -> dict:
    """The maze's wall rectangles in mesh millimetres; the inner wall sections are solid (their hollow insides are
    unreachable)."""
    return {
        "wall_left": (-25, 0, -725, 25), "wall_right": (1450, 1475, -725, 25),
        "wall_top": (-25, 1475, 0, 25), "wall_bottom": (-25, 1475, -725, -700),
        "notch_lower": (350, 550, -725, -350), "notch_upper": (900, 1100, -350, 25),
    }


def _bumps(spec: mujoco.MjSpec) -> None:
    """The maze's ridge (a prism across the upper passage, mesh y 0 to -350) and mound."""
    wb = spec.worldbody
    verts = []
    for y in (-350, 0):
        for x, z in ((350, 0.0), (550, 0.0), (450, 0.055)):
            verts.append([*w(x, y), z])
    spec.add_mesh(name="ridge", uservert=np.array(verts, dtype=float).ravel().tolist())
    wb.add_geom(name="ridge", type=mujoco.mjtGeom.mjGEOM_MESH, meshname="ridge", contype=CONTYPE,
                conaffinity=CONAFFINITY, group=GROUP, material="obstacle")
    # Mound: a spherical cap fitted to the mesh's vertices.
    h, a = 0.0324, 0.1467
    R = (a * a + h * h) / (2 * h)
    cx, cy = w(723.7, -293.4)
    wb.add_geom(name="mound", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[R, 0, 0], pos=[cx, cy, h - R],
                contype=CONTYPE, conaffinity=CONAFFINITY, group=GROUP, material="obstacle")


def add_course(spec: mujoco.MjSpec, steps: bool = True, obstacles: bool = True, bumps: bool = True,
               stairs: tuple = (), room: bool = False, pillars: tuple = ()) -> None:
    """The maze. obstacles=False: the walls only (no ridge, mound, steps or platform). bumps=False: no ridge and no
    mound. stairs: the tops (mm) of equal-depth steps between x 900 and 1100, in place of the three 15 mm steps.
    room: 1 m high walls about 1.5 m around the course, as the room a real course stands in (a lidar pitched up on a step
    sees over the course's walls). pillars: (x, y, size) in mm, x from the left wall and y from the top wall: square
    pillars as high as the walls."""
    wb = spec.worldbody
    add_materials(spec)
    for name, (x0, x1, y0, y1) in maze_walls_mm().items():
        _box(wb, name, x0, x1, y0, y1, 0.0, WALL_H, "wall")
    if not obstacles:
        return
    if bumps:
        _bumps(spec)
    # Steps. steps=False leaves a gap in front of the platform instead, for tests.
    if steps and stairs:
        d = 200.0 / len(stairs)
        for i, top in enumerate(stairs):
            _box(wb, f"step_{i + 1}", 900 + i * d, 900 + (i + 1) * d, -700, -350, 0.0, top / 1000.0, "obstacle")
    elif steps:
        for i, (x0, x1) in enumerate(((900, 966.7), (966.7, 1033.3), (1033.3, 1100))):
            _box(wb, f"step_{i + 1}", x0, x1, -700, -350, 0.0, 0.015 * (i + 1), "obstacle")
    _box(wb, "platform", 1100, 1450, -700, 0, 0.0, PLATFORM_Z, "goal")
    for i, (px, py, size) in enumerate(pillars):
        _box(wb, f"pillar_{i + 1}", px - size / 2, px + size / 2, -py - size / 2, -py + size / 2, 0.0, WALL_H, "obstacle")
    if room:
        for name, (x0, x1, y0, y1) in {"room_w": (-1525, -1475, -1900, 1200), "room_e": (2925, 2975, -1900, 1200),
                                       "room_s": (-1525, 2975, -1900, -1850), "room_n": (-1525, 2975, 1150, 1200)}.items():
            _box(wb, name, x0, x1, y0, y1, 0.0, 1.0, "wall")


def add_floor(spec: mujoco.MjSpec) -> None:
    """The floor plane, in grey checker squares of ``FLOOR_TILE``, and a plain sky behind the course (both for videos)."""
    spec.add_texture(name="floor_tiles", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                     rgb1=[0.46, 0.47, 0.49], rgb2=[0.55, 0.56, 0.58], width=256, height=256)
    mat = spec.add_material(name="floor_tiles", texrepeat=[1 / FLOOR_TILE] * 2, texuniform=True, reflectance=0.0)
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "floor_tiles"
    spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                     rgb1=[0.78, 0.84, 0.90], rgb2=[0.25, 0.28, 0.32], width=256, height=256)
    spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05], contype=CONTYPE,
                            conaffinity=CONAFFINITY, group=GROUP, material="floor_tiles")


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


# ---------------------------------------------------------------------------------------------------------- layouts
WALL_T = 0.025            # m: every wall's thickness (the maze's frame, and the flat layouts')
BODY = (-0.11, 0.12, 0.07)   # m: the robot's footprint about its centre: rear, nose, half width (Nav2's box, no padding)
START_CLEAR = 0.10        # m: a start's body is at least this far from the walls (the passage's width permitting)
NOSE_GAP = 0.08           # m: the "facing a wall" starts: the nose this far from the wall ahead
TARGET_R = 0.15           # m: a planar target is reached with the body's centre within this distance


@dataclass(frozen=True)
class Layout:
    name: str
    walls: dict                 # name -> (x0, x1, y0, y1), world metres; each is a box WALL_H high on the floor
    starts: dict                # name -> (x, y, yaw)
    targets: dict = field(default_factory=dict)    # name -> (x, y, radius, yaw); yaw None: the direction of travel from the start
    obstacles: bool = False     # the maze's ridge, mound, steps and platform
    pairs: tuple = ()           # (start, target) pairs worth running
    passage: float = 0.35       # m: the nominal passage width
    notes: str = ""
    bumps: bool = True          # with obstacles: the ridge and the mound too (maze_steps: False)
    stairs: tuple = ()          # with obstacles: step tops in mm (empty: the three 15 mm steps)
    room: bool = False          # with obstacles: walls of a room around the course
    pillars: tuple = ()         # with obstacles: (x, y, size) mm from the left and top walls (add_course)


def _r(v):
    return round(float(v), 6)


def _rect(x0, x1, y0, y1):
    return (_r(x0), _r(x1), _r(y0), _r(y1))


def _facing_wall(wall_ahead: float, room: float) -> float:
    """How far behind a wall the body's centre goes so the nose is NOSE_GAP from it; ``room``: the free length from that
    wall back to the wall behind (if the body would then be within 0.03 m of the wall behind, it is centred instead)."""
    length = BODY[1] - BODY[0]
    gap = NOSE_GAP if room - length - NOSE_GAP >= 0.03 else (room - length) / 2
    return wall_ahead + gap + BODY[1]


# --- the maze, and its walls alone
def _maze_course(name: str, obstacles: bool = True, bumps: bool = True, stairs: tuple = (),
                 pillars: tuple = ()) -> Layout:
    walls = {}
    for n, (x0, x1, y0, y1) in maze_walls_mm().items():
        (ax, ay), (bx, by) = w(x0, y0), w(x1, y1)
        walls[n] = (ax, bx, ay, by)          # not rounded: the same numbers as add_course's boxes
    if obstacles and not bumps:     # scored as a flat layout is (course_run: Nav2 arrived, within the radius)
        targets = {"platform_north": (0.55, 0.15, TARGET_R, math.pi / 2)}   # the platform's far end, facing up its passage
        if stairs:
            targets["platform_low"] = (0.55, -0.10, TARGET_R, 0.0)            # the platform, facing along it
            return Layout(name, walls, STARTS, targets, True,
                          (("left_top", "platform_low"), ("left_bottom_north", "platform_low")), bumps=False,
                          stairs=tuple(stairs), room=True, pillars=tuple(pillars),
                          notes=f"the maze's walls, stairs {stairs} mm, platform, a room around"
                                + (f", pillars {pillars}" if pillars else ""))
        return Layout(name, walls, STARTS, targets, True, (("left_top", "platform_north"),), bumps=False,
                      notes="the maze without the ridge and the mound: walls, steps, platform")
    if obstacles:       # the maze's scored targets and routes are course_run's own (platform, steps_foot, steps_route)
        return Layout(name, walls, STARTS, {}, True, (("left_top", "platform"), ("left_bottom_north", "platform")),
                      notes="the maze: walls, ridge, mound, steps, platform")
    targets = {
        "goal": (0.55, -0.10, TARGET_R, 0.0),              # where course_run's platform goal is in the maze
        "steps_foot": (0.055, -0.175, TARGET_R, 0.0),      # the lower passage, before where the steps are
        "middle": (0.0, 0.0, TARGET_R, -math.pi / 2),      # the middle area, between the two wall sections, heading down
        "start": (-0.55, 0.0, TARGET_R, None),             # back in the start area
    }
    return Layout(name, walls, STARTS, targets, False,
                  (("left_top", "goal"), ("left_bottom_north", "goal"), ("wall_nose", "goal"), ("wall_side", "goal")),
                  notes="the maze's walls on a flat floor")


# --- a U: the start at the top of the left arm, the goal at the top of the right arm, a wall between them. Change these
# to match your own course; everything else follows.
U_MAZE = {
    "passage": 0.35,      # m: each arm's inside width
    "length": 1.00,       # m: the arms' inside length (y)
    "gap": 0.35,          # m: the opening under the centre wall (the U's turn)
}


def _u_maze(name: str = "u_maze", passage: float = U_MAZE["passage"], length: float = U_MAZE["length"],
            gap: float = U_MAZE["gap"]) -> Layout:
    t, hy = WALL_T, length / 2
    hx = passage + t / 2                      # the inside's half width: two arms and the centre wall
    walls = {
        "wall_left": _rect(-hx - t, -hx, -hy - t, hy + t), "wall_right": _rect(hx, hx + t, -hy - t, hy + t),
        "wall_top": _rect(-hx - t, hx + t, hy, hy + t), "wall_bottom": _rect(-hx - t, hx + t, -hy - t, -hy),
        "wall_centre": _rect(-t / 2, t / 2, -hy + gap, hy),
    }
    ax = (t + passage) / 2                    # the arms' centre lines: x = -ax (left), +ax (right)
    y_top = hy - START_CLEAR - (-BODY[0])     # facing down the arm: the rear START_CLEAR from the top wall
    starts = {
        "down": (_r(-ax), _r(y_top), -math.pi / 2),                               # facing down the arm: the easy one
        "centre_wall": (_r(-_facing_wall(t / 2, passage)), _r(y_top), 0.0),       # sideways: the nose at the centre wall
        "top_wall": (_r(-ax), _r(hy - NOSE_GAP - BODY[1]), math.pi / 2),          # facing the top wall, away from the way out
    }
    targets = {"goal": (_r(ax), _r(y_top), TARGET_R, math.pi / 2)}                # the top of the right arm, heading up it
    return Layout(name, walls, starts, targets, False, tuple((s, "goal") for s in starts), passage,
                  notes=f"U: two arms {passage} m wide, {length} m long inside, a {gap} m opening under the centre wall")


# --- a small maze on a grid of square cells one passage wide. Cells are (column, row), column 0 on the left (-x), row 0
# at the bottom (-y). MAZE_OPEN lists the pairs of neighbouring cells with no wall between them; every other cell edge,
# and the outside, is a wall.
#
#     row 2   A > B   G > H        A (0,2): a dead end, the usual start       the way through: A B C D . E F G H I J
#                 v   ^   v        K (0,1): a dead end right behind A's wall  U-turns: around the wall between columns
#     row 1   K   C   F   I                 (5 moves from A by the path)        1 and 2 (D to E), and between 2 and 3 (G to H)
#             ^   v   ^   v        J (3,0): the far end
#     row 0   L < D > E   J        L (0,0): the corner on the way to K
MAZE_COLS, MAZE_ROWS = 4, 3
MAZE_OPEN = (
    ((0, 2), (1, 2)), ((1, 2), (1, 1)), ((1, 1), (1, 0)), ((1, 0), (0, 0)), ((0, 0), (0, 1)), ((1, 0), (2, 0)),
    ((2, 0), (2, 1)), ((2, 1), (2, 2)), ((2, 2), (3, 2)), ((3, 2), (3, 1)), ((3, 1), (3, 0)),
)


def _grid(name: str, passage: float) -> Layout:
    t, pitch = WALL_T, passage + WALL_T
    x0, y0 = -(MAZE_COLS * pitch + t) / 2, -(MAZE_ROWS * pitch + t) / 2      # the outer corner; the maze is centred
    opened = {frozenset(e) for e in MAZE_OPEN}

    def closed(a, b):
        inside = all(0 <= c < MAZE_COLS and 0 <= r < MAZE_ROWS for c, r in (a, b))
        return not inside or frozenset((a, b)) not in opened

    walls = {}
    for i in range(MAZE_COLS + 1):            # walls along y, on the line between columns i-1 and i; runs are merged
        r = 0
        while r < MAZE_ROWS:
            if not closed((i - 1, r), (i, r)):
                r += 1
                continue
            r1 = r
            while r1 + 1 < MAZE_ROWS and closed((i - 1, r1 + 1), (i, r1 + 1)):
                r1 += 1
            walls[f"wall_v{i}_{r}"] = _rect(x0 + i * pitch, x0 + i * pitch + t, y0 + r * pitch, y0 + (r1 + 1) * pitch + t)
            r = r1 + 1
    for j in range(MAZE_ROWS + 1):            # walls along x, on the line between rows j-1 and j
        c = 0
        while c < MAZE_COLS:
            if not closed((c, j - 1), (c, j)):
                c += 1
                continue
            c1 = c
            while c1 + 1 < MAZE_COLS and closed((c1 + 1, j - 1), (c1 + 1, j)):
                c1 += 1
            walls[f"wall_h{j}_{c}"] = _rect(x0 + c * pitch, x0 + (c1 + 1) * pitch + t, y0 + j * pitch, y0 + j * pitch + t)
            c = c1 + 1

    def cell(c, r):
        return x0 + t + c * pitch + passage / 2, y0 + t + r * pitch + passage / 2

    back = max(0.0, START_CLEAR - BODY[0] - passage / 2)      # facing out of a dead end: the rear START_CLEAR from its end wall
    ax, ay = cell(0, 2)
    kx, ky = cell(0, 1)
    jx, jy = cell(3, 0)
    fx, fy = cell(2, 1)
    wall_west = x0 + t                                         # the left outer wall's inside face
    k_top = y0 + t + pitch + passage                           # the wall between K and A, K's side
    starts = {
        "nw": (_r(ax + back), _r(ay), 0.0),                                    # A, facing the way out
        "nw_west": (_r(_facing_wall(wall_west, 2 * passage + t)), _r(ay), math.pi),   # A, facing its end wall
        "dead_end": (_r(kx), _r(k_top - NOSE_GAP - BODY[1]), math.pi / 2),     # K, facing its end wall (A is behind it)
        "se": (_r(jx), _r(jy + back), math.pi / 2),                            # J, facing the way out
    }
    targets = {
        "se": (_r(jx), _r(jy), TARGET_R, -math.pi / 2),        # the far end, entered heading down
        "dead_end": (_r(kx), _r(ky), TARGET_R, math.pi / 2),   # behind A's wall, entered heading up
        "nw": (_r(ax), _r(ay), TARGET_R, math.pi),             # A, entered heading left
        "mid": (_r(fx), _r(fy), TARGET_R, math.pi / 2),        # F, just past the first U-turn, heading up
    }
    pairs = (("nw", "mid"), ("nw", "se"), ("nw", "dead_end"), ("nw_west", "dead_end"), ("dead_end", "nw"),
             ("dead_end", "se"), ("se", "nw"))
    return Layout(name, walls, starts, targets, False, pairs, passage,
                  notes=f"{MAZE_COLS} x {MAZE_ROWS} cells, passages {passage} m")


LAYOUTS = {
    "maze": _maze_course("maze"),
    "maze_walls": _maze_course("maze_walls", obstacles=False),
    "maze_steps": _maze_course("maze_steps", bumps=False),
    "maze_stairs": _maze_course("maze_stairs", bumps=False, stairs=(20, 30, 40, 50)),
    "maze_stairs3": _maze_course("maze_stairs3", bumps=False, stairs=(30, 40, 50, 55)),
    # maze_stairs with one 50 mm pillar (x, y mm from the left and top walls): just past the lower notch's corner, in
    # the open middle, and before the stairs
    "maze_pillar_a": _maze_course("maze_pillar_a", bumps=False, stairs=(20, 30, 40, 50), pillars=((600, 330, 50),)),
    "maze_pillar_b": _maze_course("maze_pillar_b", bumps=False, stairs=(20, 30, 40, 50), pillars=((750, 500, 50),)),
    "maze_pillar_c": _maze_course("maze_pillar_c", bumps=False, stairs=(20, 30, 40, 50), pillars=((820, 640, 50),)),
    "u_maze": _u_maze(),
    "grid35": _grid("grid35", 0.35),
    "grid30": _grid("grid30", 0.30),
}


def get_layout(name: str = "maze") -> Layout:
    """The layout by name."""
    if name not in LAYOUTS:
        raise KeyError(f"unknown layout {name!r} (known: {', '.join(LAYOUTS)})")
    return LAYOUTS[name]


def get_start(layout: str, start: str):
    """(x, y, yaw) of a layout's start; an unknown name is an error that lists the layout's starts."""
    starts = get_layout(layout).starts
    if start not in starts:
        raise KeyError(f"layout {layout!r} has no start {start!r} (it has: {', '.join(starts)})")
    return starts[start]


def add_layout(spec: mujoco.MjSpec, name: str = "maze", steps: bool = True) -> Layout:
    """Add the layout's shapes to the world (the floor is ``add_floor``'s). ``steps`` is the maze's."""
    layout = get_layout(name)
    if layout.obstacles:
        add_course(spec, steps=steps, bumps=layout.bumps, stairs=layout.stairs, room=layout.room,
                   pillars=layout.pillars)
        return layout
    add_materials(spec)
    for wall, (x0, x1, y0, y1) in layout.walls.items():
        spec.worldbody.add_geom(name=wall, type=mujoco.mjtGeom.mjGEOM_BOX,
                                size=[abs(x1 - x0) / 2, abs(y1 - y0) / 2, WALL_H / 2],
                                pos=[(x0 + x1) / 2, (y0 + y1) / 2, WALL_H / 2],
                                contype=CONTYPE, conaffinity=CONAFFINITY, group=GROUP, material="wall")
    return layout


def free_span(walls: dict, x: float, y: float):
    """Free distance from (x, y) to the nearest wall along -x, +x, -y, +y (inf where there is none): for checking a
    layout's passage widths and its starts' clearances from the wall table."""
    out = [math.inf] * 4
    for x0, x1, y0, y1 in walls.values():
        x0, x1, y0, y1 = min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1)
        if y0 <= y <= y1:
            if x1 <= x:
                out[0] = min(out[0], x - x1)
            if x0 >= x:
                out[1] = min(out[1], x0 - x)
        if x0 <= x <= x1:
            if y1 <= y:
                out[2] = min(out[2], y - y1)
            if y0 >= y:
                out[3] = min(out[3], y0 - y)
    return tuple(out)


def body_clearance(walls: dict, x: float, y: float, yaw: float) -> float:
    """The smallest distance from the footprint box (BODY) at a pose to any wall; negative inside a wall."""
    ex = np.concatenate([np.linspace(BODY[0], BODY[1], 24), np.full(15, BODY[1]), np.linspace(BODY[1], BODY[0], 24),
                         np.full(15, BODY[0])])
    ey = np.concatenate([np.full(24, -BODY[2]), np.linspace(-BODY[2], BODY[2], 15), np.full(24, BODY[2]),
                         np.linspace(BODY[2], -BODY[2], 15)])
    px = x + math.cos(yaw) * ex - math.sin(yaw) * ey
    py = y + math.sin(yaw) * ex + math.cos(yaw) * ey
    best = math.inf
    for x0, x1, y0, y1 in walls.values():
        x0, x1, y0, y1 = min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1)
        dx = np.maximum(np.maximum(x0 - px, px - x1), 0)
        dy = np.maximum(np.maximum(y0 - py, py - y1), 0)
        inside = (px > x0) & (px < x1) & (py > y0) & (py < y1)
        d = np.where(inside, -np.minimum.reduce([px - x0, x1 - px, py - y0, y1 - py]), np.hypot(dx, dy))
        best = min(best, float(d.min()))
    return best


def as_dict(layout: Layout) -> dict:
    """The layout as plain lists (for JSON: the plotting tools read it without MuJoCo)."""
    return {"name": layout.name, "passage": layout.passage, "obstacles": layout.obstacles, "notes": layout.notes,
            "walls": {k: [float(v) for v in r] for k, r in layout.walls.items()},
            "starts": {k: [float(v) for v in s] for k, s in layout.starts.items()},
            "targets": {k: [float(t[0]), float(t[1]), float(t[2]), None if t[3] is None else float(t[3])]
                        for k, t in layout.targets.items()},
            "pairs": [list(p) for p in layout.pairs]}


if __name__ == "__main__":       # python -m mini_pupper_4_mujoco.course [NAME ...]: the tables as JSON
    import json
    import sys
    print(json.dumps({n: as_dict(get_layout(n)) for n in (sys.argv[1:] or LAYOUTS)}, indent=1))
