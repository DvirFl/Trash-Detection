"""Pinhole camera on the rover. Optical frame: x right, y down, z forward."""
from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

BASE_Z = 0.273745                    # base_link height above flat ground (osr.urdf.xacro)


def rot(axis: str, a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array({"x": [[1, 0, 0], [0, c, -s], [0, s, c]],
                     "y": [[c, 0, s], [0, 1, 0], [-s, 0, c]],
                     "z": [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axis])


ROVER_FRONT, ROVER_SIDE = 0.38, 0.33 # outer wheel edges plus a margin, in base_link

# Columns: optical x, y, z axes for a camera that looks along base x.
LOOK_FORWARD = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)


@dataclass(frozen=True)
class Camera:
    width: int
    height: int
    f: float                         # pixels
    R: np.ndarray                    # base <- optical
    t: np.ndarray                    # camera centre in base_link

    @classmethod
    def mast(cls, width=1920, height=1440, hfov=np.radians(66), pitch=np.radians(50), pos=(0.165, 0.0, 0.50)):
        f = width / 2 / np.tan(hfov / 2)
        return cls(width, height, f, rot("y", pitch) @ LOOK_FORWARD, np.array(pos, float))

    @property
    def c(self) -> np.ndarray:
        return np.array([self.width / 2, self.height / 2])

    def perturbed(self, rpy, dt) -> "Camera":
        """Same camera with a mounting error, for simulation."""
        return replace(self, R=rot("z", rpy[2]) @ rot("y", rpy[1]) @ rot("x", rpy[0]) @ self.R, t=self.t + dt)

    def rays(self, px) -> np.ndarray:
        """Ray directions in base_link with unit optical z, so point = t + depth * ray."""
        px = np.atleast_2d(px)
        d = np.column_stack([(px - self.c) / self.f, np.ones(len(px))])
        return d @ self.R.T

    def project(self, points) -> tuple[np.ndarray, np.ndarray]:
        """Pixels and depths of base_link points."""
        q = (np.atleast_2d(points) - self.t) @ self.R
        with np.errstate(divide="ignore", invalid="ignore"):
            return q[:, :2] / q[:, 2:] * self.f + self.c, q[:, 2]

    def on_plane(self, px, normal, d) -> np.ndarray:
        """Where pixel rays meet the plane normal . p = d."""
        r = self.rays(px)
        return self.t + r * ((d - self.t @ normal) / (r @ normal))[:, None]

    def sees(self, points, margin=40) -> np.ndarray:
        px, z = self.project(points)
        return (z > 0) & (px > margin).all(1) & (px < [self.width - margin, self.height - margin]).all(1)
