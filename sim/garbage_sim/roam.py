"""A crew whose stops come from the vision thread's planner: anywhere, at any heading, with the work dealt out to the arms."""
from __future__ import annotations

import os
import sys
from pathlib import Path

import numpy as np

from . import reach
from .collect import DRIFT, Crew

VISION_DIR = Path(os.environ.get("ROVER_VISION_DIR") or Path(__file__).resolve().parents[2] / "vision")
sys.path.insert(0, str(VISION_DIR))
from rover_vision.crew import Motion, plan_stop  # noqa: E402

CYCLE, CHANGE = 8.4, 20.0      # s per item and per gripper change, as planned
WRIST = .06                    # position error that the wrist camera can correct [m]
KINDS = "tweezer", "tines"


def within(arm: str, kind: str, xy) -> bool:
    return bool(reach.planned(arm, kind, np.array([xy]))[0])


class Roamer(Crew):
    def _pose(self) -> np.ndarray:
        return np.array([*self.base()[0][:2], self.heading()])

    def _items(self) -> list[tuple]:
        """What the planner knows: (id, x, y, kind, value). Items not seen for long, or missed before, count less."""
        p, R = self.base()
        xy = self._look() @ R[:2, :2].T + p[:2]
        value = np.where(DRIFT * self.since < .8 * WRIST, 1.0, .3) * .5 ** self.fails
        return [(i, *map(float, xy[i]), self.kinds[i], float(value[i]))
                for i in np.flatnonzero(self.open & self.known & ~self.taken)]

    def _go(self, goal: np.ndarray) -> None:
        """Turn, drive straight, forwards or backwards, and turn. Arms up; they may still be over the bins."""
        t0, here, drive0 = self.d.time, self._pose(), self.driving
        d = goal[:2] - here[:2]
        if (dist := np.hypot(*d)) > .03:
            way = np.arctan2(d[1], d[0])
            bend = lambda a: abs((a + np.pi) % (2 * np.pi) - np.pi)  # noqa: E731
            cost = [bend(way + k - here[2]) + bend(goal[2] - way - k) for k in (0, np.pi)]
            back = cost[1] < cost[0]
            h = way + np.pi * back
            self._turn(h)
            at = self.base()[0]
            self.lane, self.lane_x = (at[1], h), at[0]
            self._advance(dist, lambda: (self._look(), np.inf)[1], back)
        self._turn(goal[2])
        self.turning += self.d.time - t0 - (self.driving - drive0)
        self.ready_at = self.d.time + 2.0

    def _turn(self, h: float) -> None:
        if abs((h - self.heading() + np.pi) % (2 * np.pi) - np.pi) > np.radians(2):
            self._spin_to(h)

    def _collect(self, xy0: np.ndarray) -> None:
        kinds = dict(self.setup.passes[0])
        options = [(a, k) for a in self.arms for k in (kinds[a], *(x for x in KINDS if self.setup.change and x != kinds[a]))]
        shared = {(a, "tweezer"): 0.0 for a in ("fl", "fr")}
        free_at = dict.fromkeys(self.arms, 0.0)
        while True:
            stop = plan_stop(tuple(self._pose()), self._items(), within, dict.fromkeys(options, CYCLE),
                             {a: max(t - self.d.time, 0) for a, t in free_at.items()}, fitted=kinds,
                             change=dict.fromkeys(options, CHANGE) if self.setup.change else None, shared=shared,
                             drive_on=True, motion=Motion())
            if stop is None:
                return
            self._go(np.array(stop.pose))
            while self.d.time < self.ready_at:
                self.step()
            new = {a: stop.grippers[a] for a in self.arms}
            if new != kinds:
                self._finish_jobs()
                self._change(new)
                kinds = new
            self._work({a: list(ids) for a, ids in stop.jobs.items()})
            free_at = {a: self.d.time + (CYCLE / 2 if a in self.jobs else 0) for a in self.arms}

    def _work(self, jobs: dict[str, list[int]]) -> None:
        """Let each arm do its share of this stop. Returns once no arm is at the ground and nothing is left."""
        idle = 0.0
        while True:
            xy = self._look()
            for a, arm in self.arms.items():
                if a in self.jobs:
                    continue
                todo = [i for i in jobs[a] if self.open[i] and not self.taken[i] and (a, i) not in self.barred]
                i = next((i for i in todo if self._free_to_start(arm, xy[i])), None)
                if i is not None:
                    jobs[a].remove(i)
                    self.taken[i], arm.grounded = True, True
                    self.jobs[a] = self._job(arm, i)
                elif not self._parked(arm):
                    self.jobs[a] = self._park(arm)
            left = any(self.open[i] and (a, i) not in self.barred for a, ids in jobs.items() for i in ids)
            if not any(arm.grounded for arm in self.arms.values()):
                if not left:
                    return
                idle = idle + .02 if not self.jobs else 0.0
                if idle > 1.0:                            # nobody can start: count it as a failed try
                    for i in {i for ids in jobs.values() for i in ids}:
                        self.fails[i] += 1
                        self.open[i] &= self.fails[i] < self.tries
                        self.failure.setdefault(i, "no arm could start")
                    return
            for _ in range(round(.02 / self.dt)):
                self.step()

