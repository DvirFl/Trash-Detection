"""Keeps arms apart by reserving the space each motion sweeps.

Before a piece of work an arm turns the whole path, there and back to a raised pose, into a cloud of points
along its links. It waits, raised, until the cloud is clear of everything the other arms hold, then keeps it
until the work is done. An arm therefore never has to wait low down or inside a bin, where it blocks others.
"""
from __future__ import annotations

from math import radians

import numpy as np
from scipy.spatial import cKDTree

from .planner import ARMS
from .rover import design

MARGIN = .006
PER_LINK, STEP = 6, radians(7)
# upper arm, forearm, hand, wrist camera, shoulder column
RADII = np.array([.028] * 2 * PER_LINK + [.042] * PER_LINK + [.034] + [.043] * 3)
RECHECK = .02                                                     # s between looks while waiting


def arm_points(arm: str, q: np.ndarray, hand: float) -> np.ndarray:
    """(k, len(RADII), 3) points in base_link for k joint vectors. hand: wrist axis to fingertips [m]."""
    a, q = ARMS[arm], np.atleast_2d(q)
    yaw, p1, p2, p3, roll = q[:, 0], q[:, 1], q[:, 1] + q[:, 2], q[:, 1:4].sum(1), q[:, 4]
    p0 = np.tile(np.array(a.mount) + [0, 0, a.h_shoulder], (len(q), 1))
    f, out = np.linspace(0, 1, PER_LINK)[None, :, None], []
    for length, pitch in ((a.upper, p1), (a.fore, p2), (hand, p3)):
        d = np.stack([np.cos(yaw) * np.cos(pitch), np.sin(yaw) * np.cos(pitch), -np.sin(pitch)], 1)
        wrist, p0 = p0, p0 + length * d
        out.append(wrist[:, None] * (1 - f) + p0[:, None] * f)
    up = np.stack([np.cos(yaw) * np.sin(p3), np.sin(yaw) * np.sin(p3), np.cos(p3)], 1)
    left = np.stack([-np.sin(yaw), np.cos(yaw), 0 * yaw], 1)
    top = np.cos(roll)[:, None] * up - np.sin(roll)[:, None] * left
    out.append((wrist + (design.ROLL_X + design.CAM[0] - .012) * d + (design.CAM[2] + .003) * top)[:, None])
    column = np.array(a.mount) + np.array([[0, 0, h] for h in np.linspace(0, a.h_shoulder, 3)])
    out.append(np.tile(column, (len(q), 1, 1)))
    return np.concatenate(out, 1)


def item_points(arm: str, q: np.ndarray, hand: float, kind: str, length: float) -> np.ndarray:
    """(k, 5, 3) points along a held item, which lies across the closing direction at the fingertips."""
    tip = arm_points(arm, q, hand)[:, 3 * PER_LINK - 1]
    q = np.atleast_2d(q)
    yaw, p, roll = q[:, 0], q[:, 1:4].sum(1), q[:, 4]
    up = np.stack([np.cos(yaw) * np.sin(p), np.sin(yaw) * np.sin(p), np.cos(p)], 1)
    left = np.stack([-np.sin(yaw), np.cos(yaw), 0 * yaw], 1)
    c, s = np.cos(roll)[:, None], np.sin(roll)[:, None]
    along = c * up - s * left if kind == "tweezer" else c * left + s * up      # tweezers close along y, tines along z
    return tip[:, None] + np.linspace(-.5, .5, 5)[None, :, None] * length * along[:, None]


def sweep(arm: str, path: list[np.ndarray], hand: float, held=None) -> "Cloud":
    """Cloud for a joint-space path, sampled so that no joint moves more than STEP. held: (kind, length, width)."""
    qs = [path[0][None]]
    for a, b in zip(path, path[1:]):
        n = max(int(np.ceil(np.abs(b - a)[:4].max() / STEP)), 1)
        qs.append(a + (b - a) * np.linspace(0, 1, n + 1)[1:, None])
    return body(arm, np.concatenate(qs), hand, held)


def body(arm: str, q: np.ndarray, hand: float, held=None) -> "Cloud":
    """Cloud for joint vectors q, with the held item if there is one."""
    extra = [] if held is None else [(held[2] / 2 + .02, item_points(arm, q, hand, held[0], held[1]))]
    return Cloud(arm_points(arm, q, hand), extra)


class Cloud:
    """Reserved points, grouped by radius in search trees."""

    def __init__(self, points: np.ndarray, extra: list[tuple[float, np.ndarray]] = ()):
        flat = np.broadcast_to(RADII, points.shape[:2])
        self.parts = [(r, points[flat == r], cKDTree(points[flat == r])) for r in np.unique(RADII)]
        self.parts += [(r, p.reshape(-1, 3), cKDTree(p.reshape(-1, 3))) for r, p in extra]

    def clear(self, other: "Cloud", margin: float = MARGIN) -> bool:
        """True when the two never come within their radii plus the margin."""
        for ra, pts, _ in self.parts:
            for rb, _, tree in other.parts:
                reach = ra + rb + margin
                if np.isfinite(tree.query(pts, distance_upper_bound=reach)[0]).any():
                    return False
        return True


def aside(arm: str) -> dict[str, float]:
    """Pose out of the other arm's way. Arms v1.1 gives only the turret angle, later versions the whole pose."""
    a = design.ASIDE[arm]
    return dict(a) if isinstance(a, dict) else design.TRANSIT[arm] | {"turret": a}


def rest(arm: str) -> dict[str, float]:
    """Joint angles of an idle arm. Front arms rest raised and turned forward: folded at their side, as in
    design.CARRY, they block almost half of a rear arm's reach. Rear arms rest 12 deg higher than CARRY, clear of
    the wheel, and turned out of the way of long items on their way from a front arm to the bin."""
    if arm[0] == "f":
        pose = design.TRANSIT[arm] | {"turret": design.BY_NAME[arm].side * radians(30)}
    else:
        pose = design.CARRY[arm] | {"upper": design.CARRY[arm]["upper"] - radians(12),
                                    "turret": design.BY_NAME[arm].side * radians(122)}
    return {j: float(pose[j]) for j in design.JOINTS}


class Stuck(Exception):
    """An arm waited too long for space."""


class Guard:
    def __init__(self, dt: float):
        self.dt = dt
        self.space: dict[str, Cloud] = {}
        self.waited: dict[str, float] = {}
        self.blocking: set[str] = set()                    # arms in someone's way at the last look
        self.resting: set[str] = set()                     # parked arms without a job: waiting for them is useless
        self.blocked: dict[tuple[str, str], float] = {}    # (waiting arm, arm in its way) -> seconds

    def place(self, arm) -> None:
        """Reserve only where the arm stands."""
        self.space[arm.arm] = body(arm.arm, arm.q, arm.hand, arm.held)
        self.waited.setdefault(arm.arm, 0.0)

    def blockers(self, name: str, cloud: Cloud) -> list[str]:
        return [n for n, other in self.space.items() if n != name and not cloud.clear(other)]

    def claim(self, arm, path: list[np.ndarray], patience: float):
        """Generator: wait for the path to be clear, then reserve it in place of the arm's previous space."""
        cloud, waited = sweep(arm.arm, path, arm.hand, arm.held), 0.0
        while by := self.blockers(arm.arm, cloud):
            if waited > patience or self.resting.issuperset(by):
                raise Stuck(f"{arm.arm} by {'+'.join(by)}")
            self.blocking = set(by)
            for n in by:
                self.blocked[arm.arm, n] = self.blocked.get((arm.arm, n), 0.0) + RECHECK
            waited += RECHECK
            self.waited[arm.arm] += RECHECK
            for _ in range(round(RECHECK / self.dt)):
                yield
        self.space[arm.arm] = cloud
        self.blocking.clear()
