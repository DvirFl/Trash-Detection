"""Keeps correcting the servos until their sensors show that the arm has arrived.

In the simulation this is the most important part of the arm: without it 65 butts of 85 instead of 81 (sim/README.md).
"""
from __future__ import annotations

from typing import Callable

import numpy as np

from .servos import Servos


class Follower:
    """Moves joints at limited speed. `wait(s)` lets time pass: time.sleep on the rover, physics in the simulation."""

    def __init__(self, servos: Servos, wait: Callable[[float], None], rate: float = 50., gain: float = .08, most: float = np.radians(2.9),
                 near: float = np.radians(2), lag: float = .1):
        """gain: share of the error added per step. most: limit of the sum. near: while moving, only errors below this are added up."""
        self.servos, self.wait, self.dt = servos, wait, 1 / rate
        self.gain, self.most, self.near, self.lag = gain, most, near, lag
        self.q = self.seen = servos.read()
        self.extra, self.rest = np.zeros_like(self.q), 0.0

    def step(self, q, freeze: bool = False) -> None:
        """One step with target q. freeze: keep the correction as it is, for when the hand stands on the ground."""
        q = np.asarray(q, float)
        self.seen = self.servos.read()
        self.rest = self.rest + self.dt if np.allclose(q, self.q, atol=1e-5) else 0.0
        off = q - self.seen
        if not freeze:
            add = (np.abs(off) < self.near) | (self.rest > 3 * self.lag)       # or the sum runs away while a joint lags
            self.extra = np.clip(self.extra + self.gain * off * add, -self.most, self.most)
        self.q = q
        self.servos.write(q + self.extra)
        self.wait(self.dt)

    def go(self, q, speed: float = .6, freeze: bool = False) -> None:
        """All joints together, with a smooth start and end. speed: mean of the fastest joint [rad/s]."""
        first, q = self.q.copy(), np.asarray(q, float)
        n = max(int(np.abs(q - first).max() / speed / self.dt), 1)
        for s in np.linspace(0, 1, n + 1)[1:]:
            self.step(first + (q - first) * s * s * (3 - 2 * s), freeze)

    def hold(self, seconds: float, freeze: bool = False) -> None:
        for _ in range(max(round(seconds / self.dt), 1)):
            self.step(self.q, freeze)

    def arrive(self, within: float = np.radians(.5), most: float = 2.0) -> bool:
        """Wait until the joints stand still close to their targets. False if they don't get there in time."""
        last = self.seen
        for _ in range(int(most / .1)):
            self.hold(.1)
            if np.abs(self.seen - last).max() < np.radians(.1) and np.abs(self.q - self.seen).max() < within:
                return True
            last = self.seen
        return False
