"""Ties a rover's own smooth odometry frame to the mission map, from GPS fixes or markers at known places.

The rover keeps navigating in odometry. Only what goes on the air is converted, so a better fit never makes its own map jump.
"""
from __future__ import annotations

from collections import deque

import numpy as np

# Error shared by all fixes of one receiver, which averaging can't remove (m, one axis). Typical open-sky figures, not measured.
BIAS = {"gps": 1.5, "rtk": .02, "marker": .03}


class Alignment:
    def __init__(self, window: int = 200, drift: float = .02):
        self.fixes = deque(maxlen=window)        # odometry xy, map xy, sigma, source, travelled, heading offset or None, its sigma
        self.drift, self.travelled, self.last = drift, 0.0, None
        self.angle, self.shift, self.fit = 0.0, np.zeros(2), None

    def move(self, odom_xy):
        """Call with every odometry update."""
        p = np.asarray(odom_xy, float)
        if self.last is not None:
            self.travelled += float(np.linalg.norm(p - self.last))
        self.last = p

    def add(self, odom_xy, map_xy, sigma: float, source: str = "gps", turn: float | None = None, turn_sigma: float = .02):
        """`turn`: map heading minus odometry heading, when a marker or compass gives it."""
        self.fixes.append((np.asarray(odom_xy, float), np.asarray(map_xy, float), sigma, source, self.travelled, turn, turn_sigma))
        self._solve()

    def _solve(self):
        odo, mp, s, src, at, turn, ts = zip(*self.fixes)
        bias = np.array([BIAS[k] for k in src])
        var = np.array(s) ** 2 + (self.drift * (self.travelled - np.array(at))) ** 2
        w = 1 / (var + bias ** 2)
        odo, mp = np.array(odo), np.array(mp)
        c0, c1 = w @ odo / w.sum(), w @ mp / w.sum()
        a, b = odo - c0, mp - c1
        # Heading: from the shape of the track, plus direct measurements as unit vectors with their own weight.
        cos = w @ (a * b).sum(1)
        sin = w @ (a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0])
        info = w @ (a ** 2).sum(1)
        for t, q in zip(turn, ts):
            if t is not None:
                cos, sin, info = cos + np.cos(t) / q ** 2, sin + np.sin(t) / q ** 2, info + 1 / q ** 2
        if info < 1 / .2 ** 2:                   # heading known to worse than about 11 deg
            self.fit = None
            return
        self.angle = float(np.arctan2(sin, cos))
        self.shift = c1 - self._rot() @ c0
        floor = (w @ bias ** 2) / w.sum()        # the shared error does not average out
        self.fit = c0, 1 / info, 1 / w.sum() + floor, self.travelled

    def _rot(self):
        c, s = np.cos(self.angle), np.sin(self.angle)
        return np.array([[c, -s], [s, c]])

    @property
    def ready(self) -> bool:
        return self.fit is not None

    def to_map(self, xy) -> np.ndarray:
        return np.asarray(xy, float) @ self._rot().T + self.shift

    def to_odom(self, xy) -> np.ndarray:
        return (np.asarray(xy, float) - self.shift) @ self._rot()

    def sigma(self, xy) -> float:
        """One-axis error in the map of a point given in odometry."""
        if self.fit is None:
            return 600.0
        c0, angle_var, var, at = self.fit
        return float(np.sqrt(var + angle_var * np.sum((np.asarray(xy) - c0) ** 2) + (self.drift * (self.travelled - at)) ** 2))
