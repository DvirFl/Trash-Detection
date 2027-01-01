"""Ground each arm can really work on, on a 2 cm grid in base_link.

Inverse kinematics, a collision check against the rover, and clearance from the other arms in their resting pose.
"""
from __future__ import annotations

import tempfile
from functools import lru_cache
from pathlib import Path

import mujoco
import numpy as np

from .guard import Cloud, arm_points, rest, sweep
from .rover import arms_version, design, ik, load_rover, place_gripper

CELL = .02
XS, YS = np.arange(-.90, .90, CELL), np.arange(-.90, .90, CELL)
PITCHES = np.radians((90, 75, 60))
INWARD = np.radians(35)
BACKS = (.13, .06, 0.0)                    # straight approach, as in planner.STANDOFF
WHEEL_Y, WHEEL_X = .36, .375              # litter inside |y| < WHEEL_Y must be gone before it is nearer than WHEEL_X


def _scan(arm: str, gripper: str) -> np.ndarray:
    a, g = design.BY_NAME[arm], design.GRIPPERS[gripper]
    m = load_rover({gripper: arm}).compile()
    d = mujoco.MjData(m)
    for n, pose in design.CARRY.items():
        for j, q in pose.items():
            d.joint(f"{n}_{j}").qpos[0] = q
    names = [m.body(b).name for b in m.geom_bodyid]
    mine = np.array([n.startswith((arm + "_", gripper)) for n in names])
    others = np.array([n.split("_")[0] in design.BY_NAME for n in names]) & ~mine     # they move out of the way
    hand = design.ROLL_X + design.FACE_X
    long = hand + max(t.tip for t in design.GRIPPERS.values())
    idle = [Cloud(arm_points(n, np.array(list(rest(n).values())), long)) for n in design.BY_NAME if n != arm]
    out = np.zeros((len(XS), len(YS)), bool)
    for i, x in enumerate(XS):
        for j, y in enumerate(YS):
            out[i, j] = any(_clear(m, d, a, g, x, y, p, mine, others, idle, hand + g.tip) for p in PITCHES)
    return out


def _clear(m, d, a, g, x, y, pitch, mine, others, idle, hand) -> bool:
    yaw = np.arctan2(y - a.mount[1], x - a.mount[0])
    way = np.array([np.cos(yaw) * np.cos(pitch), np.sin(yaw) * np.cos(pitch), -np.sin(pitch)])
    try:
        poses = [ik.solve(a, np.array([x, y, .004 - design.BASE_Z]) - way * b, pitch, 0.0, g) for b in BACKS]
    except ik.Unreachable:
        return False
    touch = [np.array([q[f"{a.name}_{j}"] for j in design.JOINTS]) for q in poses]
    up = np.array([design.TRANSIT[a.name][j] if j != "turret" else touch[0][0] for j in design.JOINTS])
    if a.side * up[0] < -INWARD:
        up[0] = -a.side * INWARD
    cloud = sweep(a.name, [up, *touch], hand)
    if not all(cloud.clear(c) for c in idle):
        return False
    for q in poses:
        for k, v in q.items():
            d.joint(k).qpos[0] = v
        mujoco.mj_kinematics(m, d)
        mujoco.mj_collision(m, d)
        for (i, j), s in zip(d.contact.geom, d.contact.dist):
            if s < 0 and mine[i] != mine[j] and not others[j if mine[i] else i]:
                return False
    return True


def _erode(a: np.ndarray) -> np.ndarray:
    """Drop the outermost cell, as a margin for aim and stopping errors."""
    p = np.pad(a, 1)
    return a & p[2:, 1:-1] & p[:-2, 1:-1] & p[1:-1, 2:] & p[1:-1, :-2]


@lru_cache(None)
def area(arm: str, kind: str) -> np.ndarray:
    """Boolean grid over XS x YS for an arm holding a tweezer or tines."""
    file = Path(tempfile.gettempdir()) / f"reach5_{arms_version()}_{arm}_{kind}.npy"
    if not file.exists():
        gripper = next(n for n, g in design.GRIPPERS.items() if g.kind == kind)
        np.save(file, _scan(arm, gripper))
    return _erode(np.load(file))


def can(arm: str, kind: str, xy) -> np.ndarray:
    """Which of the points (n, 2) in base_link the arm can work on."""
    xy = np.atleast_2d(xy)
    i, j = (np.rint((xy[:, k] - g[0]) / CELL).astype(int) for k, g in ((0, XS), (1, YS)))
    inside = (i >= 0) & (i < len(XS)) & (j >= 0) & (j < len(YS))
    out = np.zeros(len(xy), bool)
    out[inside] = area(arm, kind)[i[inside], j[inside]]
    return out


def planned(arm: str, kind: str, xy) -> np.ndarray:
    """`can`, without litter that the wheels would already have run over."""
    xy = np.atleast_2d(xy)
    return can(arm, kind, xy) & ((np.abs(xy[:, 1]) > WHEEL_Y) | (xy[:, 0] > WHEEL_X))


@lru_cache(None)
def lateral(arm: str, kind: str) -> np.ndarray:
    """Over YS: is there any x at which the arm can work at this offset from the lane?"""
    x, y = np.meshgrid(XS, YS, indexing="ij")
    return planned(arm, kind, np.c_[x.ravel(), y.ravel()]).reshape(x.shape).sum(0) >= 3
