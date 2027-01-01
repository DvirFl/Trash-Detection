"""Decides where the rover stops and which arm takes which item, so that the arms share the work.

The rover sweeps an area in lanes. Along a lane it drives to the stop with the most items per second, counting
the drive and the busiest arms. While it stands, a free arm first takes litter about to be lost, then litter that
fewest arms reach.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from . import reach

STEPS = np.arange(0, 1.50, .04)            # drives to consider [m]
SIGHT = {"tweezer": .60, "tines": .90}     # half width of the strip in which the detector finds small and large items [m]
SPEED, ACCEL = .25, .4                     # rover drive
LOOK = 2.0                                 # s per stop to settle and look


def drive_time(distance: float) -> float:
    return 0.0 if distance <= 0 else distance / SPEED + SPEED / ACCEL + LOOK


@dataclass(frozen=True)
class Cycle:
    ground: float = 4.8        # s from a raised pose until the item is lifted; the rover must stand still
    bin: float = 3.6           # s to drop it; arms on one side take turns


class View:
    """What each arm can take from here, and after every drive in STEPS. xy is in base_link."""

    def __init__(self, arms: dict[str, str], xy: np.ndarray, kinds: np.ndarray):
        self.xy, self.names = np.asarray(xy, float).reshape(-1, 2), list(arms)
        self.T = np.zeros((len(STEPS), len(arms), len(self.xy)), bool)
        for j, (a, k) in enumerate(arms.items()):
            own = np.flatnonzero(kinds == k)
            if len(own):
                moved = self.xy[own][None] - np.stack([STEPS, 0 * STEPS], 1)[:, None]
                self.T[:, j, own] = reach.planned(a, k, moved.reshape(-1, 2)).reshape(len(STEPS), -1)
        some = self.T.any(1)
        self.last = np.where(some.any(0), STEPS[len(STEPS) - 1 - some[::-1].argmax(0)], -1.0)   # furthest safe drive
        self.now = self.T[0]


@dataclass(frozen=True)
class Lanes:
    """n parallel lanes, the outer ones `margin` inside the area's long edges, driven back and forth."""
    n: int
    margin: float = .6

    def rows(self, width: float) -> list[tuple[float, float]]:
        """(y, heading) of each lane, for an area |y| < width / 2."""
        ys = np.linspace(-width / 2 + self.margin, width / 2 - self.margin, self.n) if self.n > 1 else [0.0]
        return [(float(y), np.pi * (k % 2)) for k, y in enumerate(ys)]


def reachable_from(arms: dict[str, str], row: tuple[float, float], y: np.ndarray, kinds: np.ndarray) -> np.ndarray:
    """Which items, at world offsets y, some arm reaches somewhere along a lane."""
    side = (y - row[0]) * np.cos(row[1])
    j = np.rint((side - reach.YS[0]) / reach.CELL).astype(int)
    ok, out = (j >= 0) & (j < len(reach.YS)), np.zeros(len(y), bool)
    for a, k in arms.items():
        line = np.convolve(reach.lateral(a, k), np.ones(5), "same") >= 5     # 4 cm to spare on both sides
        out[ok] |= (kinds[ok] == k) & line[j[ok]]
    return out & (np.abs(side) < np.vectorize(SIGHT.get)(kinds, 0.))


def last_lane(arms, rows, y, kinds) -> np.ndarray:
    """Index of the last lane from which each item can be taken, -1 if there is none."""
    R = np.array([reachable_from(arms, r, y, kinds) for r in rows])
    return np.where(R.any(0), len(rows) - 1 - R[::-1].argmax(0), -1)


class Dispatcher:
    """arms: arm -> gripper kind. patience: how many arms may run dry before the rover moves on."""

    def __init__(self, arms: dict[str, str], patience: int = 1, cycle: Cycle = Cycle()):
        self.arms, self.names, self.patience, self.cycle = arms, list(arms), patience, cycle

    def view(self, xy, kinds) -> View:
        return View(self.arms, xy, np.asarray(kinds))

    @staticmethod
    def share(can: np.ndarray) -> np.ndarray:
        """Items per arm when each item goes to the least loaded arm that reaches it, scarce items first."""
        load = np.zeros(len(can))
        n = can.sum(0)
        for i in np.argsort(n, kind="stable"):
            if n[i]:
                who = np.flatnonzero(can[:, i])
                load[who[load[who].argmin()]] += 1
        return load

    def best_drive(self, v: View, free: np.ndarray, must: np.ndarray) -> float | None:
        """Drive to the next stop, or None when nothing more that must be taken can be reached from this lane.
        must: items no later lane can take. Others are taken when it helps."""
        last = v.last[free & must]
        if not (last >= 0).any():
            return None
        limit, best, score = last[last >= 0].min(), None, 0.0
        one = self.cycle.ground + self.cycle.bin
        for s, can in zip(STEPS, v.T[:, :, free]):
            if s > limit + 1e-9:
                break
            load = np.sort(self.share(can))
            if load.any():
                # The rover leaves when `patience` arms have run dry, so count what is done until then.
                rounds = max(load[min(self.patience, len(load) - 1)], 1)
                rate = np.minimum(load, rounds).sum() / (drive_time(s) + rounds * one)
                if rate >= score:
                    best, score = float(s), rate
        return float(limit) if best is None else best

    def choose(self, v: View, arm: str, free: np.ndarray, must: np.ndarray) -> int | None:
        """Index of the item this arm should take now. free: items open to it."""
        mine = np.flatnonzero(v.now[self.names.index(arm)] & free)
        if not len(mine):
            return None
        others = v.now.sum(0)
        return int(min(mine, key=lambda i: (v.last[i] >= .03 or not must[i], not must[i], others[i], v.xy[i, 0])))

    def go_on(self, v: View, free: np.ndarray, must: np.ndarray) -> float | None:
        """Distance to drive now, 0 to stay, None when the lane is finished."""
        s = self.best_drive(v, free, must)
        if s is None or not v.now[:, free].any():
            return s
        if (v.now[:, free & must].any(0) & (v.last[free & must] < .03)).any():
            return 0.0
        dry = (~v.now[:, free].any(1)).sum()
        return s if dry >= self.patience and s > .03 else 0.0
