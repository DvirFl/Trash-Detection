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
                 near: float = np.radians(4), lag: float = .1, kick: float = 12.):
        """gain: share of the error added per step. most: limit of the sum. near: while moving, only errors below this are added up."""
        self.servos, self.wait, self.dt = servos, wait, 1 / rate
        self.gain, self.most, self.near, self.lag = gain, most, near, lag
        self.q = self.seen = servos.read()
        self.jerk = kick * self.dt                                           # rad/s: how fast the lead may change per step
        self.extra, self.lead, self.rest = np.zeros_like(self.q), np.zeros_like(self.q), 0.0
        self.spent, self.phase = {}, ""                        # s in each phase, for finding what is slow

    def step(self, q, freeze: bool = False, gain: float | None = None) -> None:
        """One step with target q. freeze: keep the correction as it is, for when the hand stands on the ground.
        gain: another gain for this step."""
        q = np.asarray(q, float)
        self.seen = self.servos.read()
        self.rest = self.rest + self.dt if np.allclose(q, self.q, atol=1e-5) else 0.0
        self.lead = self.lead + np.clip((q - self.q) / self.dt - self.lead, -self.jerk, self.jerk)
        ahead = self.lag * self.lead                                             # the servo trails a moving target by this much
        off = q - self.seen
        if not freeze:
            add = (np.abs(off) < self.near) | (self.rest > 3 * self.lag)       # or the sum runs away while a joint lags
            self.extra = np.clip(self.extra + (gain or self.gain) * off * add, -self.most, self.most)
        self.q = q
        self.servos.write(q + self.extra + ahead)
        self.wait(self.dt)
        self.spent[self.phase] = self.spent.get(self.phase, 0.0) + self.dt

    def go(self, *via, speed: float = 1.2, hurry: float = 6.0, blend: float = .4, hand: Callable | None = None, hand_speed: float = np.inf) -> None:
        """Through the poses in `via` to the last one, without stopping between. speed [rad/s] and hurry [rad/s2]: limits of every
        joint. blend: how much of each leg overlaps the next, which rounds the corners. hand: joints -> where the hand is [m], which then moves no faster than hand_speed."""
        poses = [self.q.copy(), *(np.asarray(q, float) for q in via)]
        legs, begin, t = [], 0.0, 0.0
        for a, b in zip(poses, poses[1:]):
            far = np.abs(b - a).max()
            if far < 1e-6:
                continue
            t = max(1.5 * far / speed, np.sqrt(6 * far / hurry))
            legs.append((begin, t, b - a))
            begin += t * (1 - blend)
        if not legs:
            return
        total = max(s + n for s, n, _ in legs)                       # a short last leg may end before the one ahead of it
        glide = lambda t: sum(d * (u := np.clip((t - s) / n, 0, 1)) * u * (3 - 2 * u) for s, n, d in legs)  # noqa: E731
        fine = np.array([glide(t) for t in np.linspace(0, total, 100)])
        stretch = np.abs(np.diff(fine, axis=0)).max() / (total / 99) / speed                # overlapping legs add up
        if hand and hand_speed < np.inf:
            way = np.array([hand(poses[0] + d) for d in fine])
            stretch = max(stretch, np.linalg.norm(np.diff(way, axis=0), axis=1).max() / (total / 99) / hand_speed)
        total_slow = total * max(1.0, stretch)
        n = max(int(np.ceil(total_slow / self.dt)), 1)
        for t in np.linspace(0, total, n + 1)[1:]:
            self.step(poses[0] + glide(t))

    def hold(self, seconds: float, freeze: bool = False) -> None:
        for _ in range(max(round(seconds / self.dt), 1)):
            self.step(self.q, freeze)

    def arrive(self, within: float = np.radians(.5), still: float = np.radians(.1), most: float = 2.0) -> bool:
        """Wait until the joints stand still close to their targets. still: most movement in 0.1 s. False if it takes too long."""
        seen = [self.seen]
        for _ in range(round(most / self.dt)):
            self.hold(self.dt)
            seen = [*seen[-round(.1 / self.dt):], self.seen]
            if len(seen) > round(.1 / self.dt) and np.ptp(seen, axis=0).max() < still and np.abs(self.q - self.seen).max() < within:
                return True
        return False
