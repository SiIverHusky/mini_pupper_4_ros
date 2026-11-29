# SPDX-License-Identifier: Apache-2.0
"""Joint <-> servo (knee rod) <-> dd, names, the record, the attitude maths. No port."""
import ast
import math
import re
import sys

import numpy as np
import pytest
from conftest import C, PACKAGED, WORKSHOP

from mini_pupper_4_driver import core as dc
from mp4_rl import paths

CONTRACTS = {"test": C, "packaged": PACKAGED}
F = np.float32


def walker_module():
    sys.path.insert(0, str(WORKSHOP / "mini_pupper_4_rl_walker" / "mini_pupper_4_rl_walker"))
    import walker
    return walker


# ---- the stand -------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("name", CONTRACTS)
def test_stand_dd_gives_stand_joint_rad(name):
    """Not within 1e-6 rad: ``stand_dd`` is the stand quantised to firmware ticks (one tick =
    0.3027 deg), so it reads up to a tick from ``stand_rel_rad`` (the knee joint, drive minus thigh, up to two). What
    holds: ``stand_dd`` round-trips exactly and is within two ticks of ``stand_joint_rad``; ``stand_joint_rad`` itself
    rounds to within a tick of ``stand_dd``; rel 0 is ``stand_joint_rad`` exactly."""
    c = CONTRACTS[name]
    m = dc.JointMap(c)
    tick = math.radians(3100.0 / 10240.0)
    q = m.joint_from_dd(c.stand_dd)
    assert np.array_equal(m.dd_from_joint(q), np.asarray(c.stand_dd, dtype=float))
    assert np.abs(q - c.stand_joint_rad).max() <= 2 * tick + 1e-9
    assert np.abs(m.dd_from_joint(c.stand_joint_rad) - c.stand_dd).max() <= 3.1
    assert np.abs(m.joint_from_rel(np.zeros(12)) - c.stand_joint_rad).max() < 1e-12


@pytest.mark.parametrize("name", CONTRACTS)
def test_random_poses_round_trip(name):
    m = dc.JointMap(CONTRACTS[name])
    rng = np.random.default_rng(0)
    for _ in range(500):
        dd = rng.integers(150, 2950, 12)
        q = m.joint_from_dd(dd)
        assert np.abs(m.dd_exact(q) - dd).max() < 1e-6
        assert np.array_equal(m.dd_from_joint(q), dd.astype(float))
        q2 = m.c.stand_joint_rad + rng.uniform(-1.0, 1.0, 12)
        assert np.abs(m.joint_from_dd(m.dd_exact(q2)) - q2).max() < 1e-9


@pytest.mark.parametrize("name", CONTRACTS)
def test_every_tick_of_every_servo_gives_its_exact_dd(name):
    """Each firmware tick (0..1023) of each servo, the others at the stand: dd -> joint -> the same dd (unrounded within
    1e-6). 12,288 values."""
    c = CONTRACTS[name]
    m = dc.JointMap(c)
    worst = 0.0
    for i in range(12):
        dd = np.tile(np.asarray(c.stand_dd, dtype=float), (1024, 1))
        dd[:, i] = c.dd_from_ticks(np.arange(1024))
        for row in dd:
            worst = max(worst, float(np.abs(m.dd_exact(m.joint_from_dd(row)) - row).max()))
    assert worst < 1e-6


def test_knee_rod_is_the_walkers():
    w = walker_module()
    obj = type("W", (), {})()
    obj.knee = dc.JointMap(PACKAGED).knee
    m = dc.JointMap(PACKAGED)
    rng = np.random.default_rng(1)
    for _ in range(200):
        q = rng.uniform(-2, 2, 12)
        assert np.allclose(m.to_servo(q), w.Walker.to_servo(obj, q), atol=0, rtol=0)
        assert np.allclose(m.to_joint(q), w.Walker.to_joint(obj, q), atol=0, rtol=0)
        assert np.abs(m.to_joint(m.to_servo(q)) - q).max() < 1e-12
    # the expected coefficients: FR, RR (-1, +1); FL, RL (+1, -1)
    assert m.knee.tolist() == [[-1, 1], [1, -1], [-1, 1], [1, -1]]


# ---- names and order: the Stanford gait, the walker ------------------------------------------------------------------
def stanford_positions(ticks12):
    """stanford_gait_controller.cpp 92-109 in float32, from the firmware ticks (the C clamps the tick, then converts)."""
    off = np.array([8, 79, 6, -4, -104, -62, -1, 36, -5, -6, 1, 25], dtype=F)
    signs = np.array([-1, 1, -1, -1, 1, 1, -1, 1, -1, -1, 1, 1], dtype=float)
    drive = np.array([0.0, 0.18360514665129954, 0.056627207580955824, 0.0, -0.18360514665129954, 0.056627207580955824] * 2)
    kth, kcalf = (-1.0, 1.0, -1.0, 1.0), (1.0, -1.0, 1.0, -1.0)
    pos = np.zeros(12)
    dds = np.zeros(12, dtype=int)
    for i in range(12):
        tick = int(ticks12[i])
        dd = int(np.trunc(F(3100.0) - F(tick) * F(3100.0) / F(1024.0)))
        phys = (F(1553.02734375) - F(dd)) / F(10.0) - off[i]
        rel = signs[i] * float(F(phys) * F(math.pi) / F(180.0))
        dds[i] = dd
        if i % 3 < 2:
            pos[i] = drive[i] + rel
        else:
            pos[i] = (drive[i] + rel - kth[i // 3] * pos[i - 1]) / kcalf[i // 3]
    return pos, dds


def test_stanford_constants_are_the_packaged_contracts():
    assert np.array_equal(PACKAGED.offsets_deg, [8, 79, 6, -4, -104, -62, -1, 36, -5, -6, 1, 25])
    src = (WORKSHOP / "mini_pupper_4_control" / "src" / "stanford_gait_controller.cpp").read_text()
    names = re.findall(r'"((?:front|back)_(?:right|left)_[a-z_]+_joint)"', src)
    assert names == dc.JOINT_NAMES


def test_stanford_stand_and_every_tick_give_exact_dd():
    m = dc.JointMap(PACKAGED)
    stand_ticks = np.asarray(PACKAGED.stand_ticks, dtype=int)
    q, dd = stanford_positions(stand_ticks)
    assert np.array_equal(m.dd_from_joint(q), dd) and np.array_equal(dd, PACKAGED.stand_dd)
    worst, bad = 0.0, 0
    for i in range(12):
        for t in range(1024):
            ticks = stand_ticks.copy()
            ticks[i] = t
            q, dd = stanford_positions(ticks)
            got = m.dd_exact(q)
            worst = max(worst, float(np.abs(got - dd).max()))
            bad += int(not np.array_equal(np.rint(got), dd))
    assert bad == 0, f"{bad} of 12288 ticks off"
    assert worst < 0.05             # float32 arithmetic in the C; whole dd after rounding


def test_walker_targets_give_exact_dd():
    """The walker's targets come from the decoder's tick-quantised rel (quantise_rel -> rel_from_dd): exact dd. Its
    ``stand_targets()`` is not quantised (``physical``, no ``quantise_rel``): it rounds to the decoder's stand dd."""
    w = walker_module()
    walker = w.Walker(str(paths.WALKER_POLICIES / "sku2"))
    m = dc.JointMap(walker.c)
    stand_q = walker.stand_targets()
    stand_dd = walker.decoder.stand_dd()
    assert np.abs(m.dd_from_joint(stand_q) - stand_dd).max() <= 3.1      # within one tick (3.03 dd)
    walker.push_joints(m.joint_from_dd(walker.c.stand_dd))
    rng = np.random.default_rng(2)
    for _ in range(30):
        q = walker.step(rng.normal(0, 0.1, 3), (0.0, 0.0, -1.0), (0.1, 0.0, 0.0))
        got = m.dd_exact(q)
        assert np.abs(got - np.rint(got)).max() < 1e-6
        walker.push_joints(q)


def test_reordered_names_give_the_same_targets(robot, make_core):
    core = make_core()
    q = C.stand_joint_rad + np.linspace(-0.1, 0.1, 12)
    core.set_targets(list(reversed(dc.JOINT_NAMES)), list(reversed(q)))
    a = core.targets()
    core.set_targets(dict(zip(dc.JOINT_NAMES, q)))
    assert np.array_equal(a, core.targets()) and np.array_equal(a, q)
    core.set_targets(["unknown_joint", dc.JOINT_NAMES[0]], [9.0, 0.05])
    assert core.targets()[0] == 0.05 and np.array_equal(core.targets()[1:], q[1:])


def test_joint_names_are_the_bridges():
    tree = ast.parse((WORKSHOP / "mini_pupper_4_mujoco" / "mini_pupper_4_mujoco" / "sim.py").read_text())
    env = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and node.targets[0].id in ("LEGS", "URDF_LEG", "URDF_JOINT", "JOINT_NAMES"):
            exec(compile(ast.Module([node], []), "sim.py", "exec"), env)
    assert env["JOINT_NAMES"] == dc.JOINT_NAMES


# ---- the record ------------------------------------------------------------------------------------------------------
def test_rolling_record_keeps_absolute_indices():
    r = dc.RollingRecord(keep=10)
    i = 0
    seen = []
    for k in range(1000):
        r.append(k)
        if k % 7 == 0:
            new = r[i:]
            i = len(r)
            seen += new
    seen += r[i:]
    assert seen == list(range(1000)) and r.lost == 0 and len(r) == 1000
    assert r.dropped >= 980 and list(r)[-1] == 999 and r[999] == 999 and r[-1] == 999
    assert r[0:] == list(r) and r.lost == r.dropped       # a stale index returns what is held and counts the rest
    items, nxt = r.since(995)
    assert items == [995, 996, 997, 998, 999] and nxt == 1000
    with pytest.raises(IndexError):
        r[0]


# ---- the attitude maths ----------------------------------------------------------------------------------------------
def test_quaternion_from_gravity():
    pitch = math.radians(30)
    w, x, y, z = dc.quaternion_from_gravity((math.sin(pitch), 0.0, -math.cos(pitch)), 0.0)
    assert np.allclose((w, x, y, z), (math.cos(pitch / 2), 0, math.sin(pitch / 2), 0))
    roll = math.radians(-20)
    w, x, y, z = dc.quaternion_from_gravity((0.0, -math.sin(roll), -math.cos(roll)), 0.3)
    # R = Rz(0.3) Rx(roll)
    assert np.allclose((w, x, y, z), (math.cos(0.15) * math.cos(roll / 2), math.cos(0.15) * math.sin(roll / 2),
                                      math.sin(0.15) * math.sin(roll / 2), math.sin(0.15) * math.cos(roll / 2)))
