"""Where the rover can drive, from depth alone. Shape is judged, not surface type, so the same code
works on paving, asphalt and short grass. Tall grass reads as an obstacle."""
from __future__ import annotations

import numpy as np

from .camera import BASE_Z, ROVER_FRONT, ROVER_SIDE, Camera

UNKNOWN, FREE, BLOCKED = -1, 0, 1


class TerrainMap:
    """Grid in the map frame. A cell is blocked by a step, a drop or a steep slope."""

    def __init__(self, bounds, cell=0.05, max_step=0.05, max_drop=0.05):
        self.x0, self.y0, x1, y1 = bounds
        self.cell, self.max_step, self.max_drop = cell, max_step, max_drop
        self.shape = int(np.ceil((x1 - self.x0) / cell)), int(np.ceil((y1 - self.y0) / cell))
        self.score = np.zeros(self.shape, np.float32)        # > 0 blocked, < 0 free
        self.avoid: dict[str, tuple] = {}                    # name -> (x, y, radius) to keep the wheels off

    def index(self, xy):
        return np.floor((np.asarray(xy) - [self.x0, self.y0]) / self.cell).astype(int)

    def inside(self, ij):
        return ((ij >= 0) & (ij < self.shape)).all(-1)

    def centre(self, ij):
        return (np.asarray(ij) + 0.5) * self.cell + [self.x0, self.y0]

    def update(self, cam: Camera, depth, pose, stride=8, max_range=2.5):
        v, u = np.mgrid[stride // 2:cam.height:stride, stride // 2:cam.width:stride]
        z = depth[v, u].ravel()
        ok = np.isfinite(z) & (z > 0.15) & (z < max_range)
        p = cam.t + cam.rays(np.column_stack([u.ravel(), v.ravel()])[ok] + 0.5) * z[ok][:, None]
        p = p[(p[:, 0] > ROVER_FRONT) | (np.abs(p[:, 1]) > ROVER_SIDE)]      # not the rover itself
        h = p[:, 2] + BASE_Z                                  # height above the rover's ground plane
        c, s = np.cos(pose[2]), np.sin(pose[2])
        ij = self.index(p[:, :2] @ np.array([[c, s], [-s, c]]) + pose[:2])
        k = self.inside(ij)
        flat, h = ij[k, 0] * self.shape[1] + ij[k, 1], h[k]
        n = np.bincount(flat, minlength=self.score.size)
        mean = np.bincount(flat, h, self.score.size) / np.maximum(n, 1)
        seen = n >= 4
        bad = seen & ((mean > self.max_step) | (mean < -self.max_drop))
        s = self.score.ravel()
        s[bad] = np.minimum(s[bad] + 1.0, 5)
        s[seen & ~bad] = np.maximum(s[seen & ~bad] - 0.5, -5)

    def state(self) -> np.ndarray:
        out = np.where(self.score > 0.9, BLOCKED, np.where(self.score < -0.4, FREE, UNKNOWN))
        for x, y, r in self.avoid.values():
            i, j = np.ogrid[:self.shape[0], :self.shape[1]]
            at = self.centre(np.stack(np.broadcast_arrays(i, j), -1))
            out[np.hypot(at[..., 0] - x, at[..., 1] - y) < r + self.cell / 2] = BLOCKED
        return out

    def blocked(self, radius: float) -> np.ndarray:
        """Cells where the rover's centre must not go."""
        import cv2
        r = int(np.ceil(radius / self.cell))
        disk = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
        return cv2.dilate((self.state() == BLOCKED).astype(np.uint8), disk) > 0
