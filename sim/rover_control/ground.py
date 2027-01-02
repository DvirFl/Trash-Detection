"""Remembers how high the foot found the ground, for the next picks close by. It makes the tip camera's aim better, above all for the needles."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class Ground:
    """Heights in the arm's own frame, against where it expects the ground. Call `moved` whenever the base drives: its tilt changes then.

    near: m, a touch says something about the ground this close to it. jump: m, a touch that differs by more means another surface, a stone
    under the foot or a slipped arm, so everything older is forgotten and the default, 0, counts again until the next touch."""
    near: float = .20
    jump: float = .006
    keep: int = 5
    touches: list[tuple[float, float, float]] = field(default_factory=list)

    def at(self, x: float, y: float) -> float:
        close = [h for a, b, h in self.touches if np.hypot(a - x, b - y) <= self.near]
        return float(np.median(close[-self.keep:])) if close else 0.0

    def felt(self, x: float, y: float, height: float) -> None:
        close = [h for a, b, h in self.touches if np.hypot(a - x, b - y) <= self.near]
        if close and abs(height - np.median(close[-self.keep:])) > self.jump:
            self.touches.clear()
            return
        self.touches.append((x, y, height))

    def moved(self) -> None:
        self.touches.clear()


class Raised:
    """Kinematics with heights counted from the ground as it was felt."""

    def __init__(self, kinematics, height: float):
        self.inner, self.height = kinematics, height

    def solve(self, x, y, height, yaw):
        return self.inner.solve(x, y, height + self.height, yaw)

    def forward(self, q):
        x, y, z, yaw = self.inner.forward(q)
        return x, y, z - self.height, yaw
