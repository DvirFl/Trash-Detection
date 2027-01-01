"""Turn a 2D oriented box plus depth into a grasp target in base_link."""
from __future__ import annotations

from dataclasses import dataclass, replace

import cv2
import numpy as np

from .camera import BASE_Z, ROVER_FRONT, ROVER_SIDE, Camera
from .types import BUTT, Detection, GraspTarget

# Lying height of small items, m. Depth noise is too large to measure it. Other items are measured.
ITEM_HEIGHT = {BUTT: 0.0078, "bottle_cap": 0.010, "stick": 0.004, "glass_shard": 0.005}
# Largest believable length and width, m: rejects, say, a bottle that looks like a butt.
MAX_SIZE = {BUTT: (0.11, 0.025), "bottle_cap": (0.06, 0.06), "can": (0.25, 0.12), "bottle": (0.40, 0.15),
            "cup": (0.25, 0.15), "stick": (0.30, 0.05), "glass_shard": (0.15, 0.15)}


@dataclass(frozen=True)
class Errors:
    """One-sigma error sources. Replace them with measured values after calibration."""
    pixel: float = 1.5
    depth_frac: float = 0.004        # of range, after averaging over the ground ring
    mount_angle: float = np.radians(0.15)
    mount_pos: float = 0.001


def fit_plane(points: np.ndarray, tol=0.006, iters=6) -> tuple[np.ndarray, float] | None:
    """Plane n . p = d by least squares with outlier rejection. n points up."""
    p = points[np.isfinite(points).all(1)]
    for _ in range(iters):
        if len(p) < 30:
            return None
        c = p.mean(0)
        n = np.linalg.svd(p - c, full_matrices=False)[2][2]
        n = n if n[2] > 0 else -n
        r = np.abs((points - c) @ n)
        p = points[r < max(tol, 1.5 * np.median(np.abs((p - c) @ n)))]
    return n, float(c @ n)


def _sample(mask, limit=3000):
    px = np.argwhere(mask)[:, ::-1]
    return px[:: max(1, len(px) // limit)]


def _mask(shape, origin, corners, scale):
    m = np.zeros(shape, np.uint8)
    c = corners.mean(0)
    cv2.fillConvexPoly(m, np.round(c + (corners - c) * scale - origin).astype(np.int32), 1)
    return m


def surface_under(cam: Camera, depth, det: Detection, height: float | None):
    """Local ground plane (n, d) around the item and the item's height. The plane is lowered when a
    small item sits below it (in a crack)."""
    flat = np.array([0.0, 0.0, 1.0]), -BASE_Z, height or 0.0
    if depth is None:
        return flat
    c, r = det.centre, 1.6 * np.linalg.norm(det.corners - det.centre, axis=1).max() + 25
    x0, y0 = np.maximum(0, (c - r)).astype(int)
    x1, y1 = np.minimum([cam.width, cam.height], c + r).astype(int)
    if x1 - x0 < 8 or y1 - y0 < 8:
        return flat
    org = np.array([x0, y0])
    near = _mask((y1 - y0, x1 - x0), org, det.corners + np.sign(det.corners - c) * 6, 1.15)

    def points(mask):
        px = _sample(mask) + org
        z = depth[px[:, 1], px[:, 0]]
        ok = np.isfinite(z) & (z > 0)
        return cam.t + cam.rays(px[ok] + 0.5) * z[ok][:, None]

    plane = fit_plane(points(near == 0))
    if plane is None:
        return flat
    n, d = plane
    item = points(_mask(near.shape, org, det.corners, 0.6))
    if len(item) >= 15:
        above = item @ n - d
        if height is None:
            return n, d, float(np.clip(np.percentile(above, 80), 0, 0.4))
        top = float(np.median(above))      # about `height` when lying on the surface, 0 if crushed
        if top < -max(0.006, 0.006 * np.linalg.norm(item.mean(0) - cam.t)):
            d += top - height
    return n, d, height or 0.0


def find_crack(cam: Camera, depth, target: GraspTarget, patch=0.06, deeper=0.006) -> GraspTarget:
    """Add crack direction and width from a close view (wrist camera, 10-20 cm away).

    Not for the mast camera: at 0.9 m its depth cannot resolve a 15 mm crack.
    """
    px, _ = cam.project(np.array(target.position) + patch * np.array([[1, 1, 0], [-1, 1, 0], [-1, -1, 0], [1, -1, 0]]))
    x0, y0 = np.maximum(0, px.min(0)).astype(int)
    x1, y1 = np.minimum([cam.width, cam.height], px.max(0)).astype(int)
    v, u = np.mgrid[y0:y1, x0:x1]
    z = depth[y0:y1, x0:x1].ravel()
    p = cam.t + cam.rays(np.column_stack([u.ravel(), v.ravel()]) + 0.5) * z[:, None]
    p = p[np.isfinite(z) & (z > 0) & (np.abs(p[:, :2] - target.position[:2]) < patch).all(1)]
    plane = fit_plane(p, tol=0.002)
    if plane is None:
        return target
    low = p[p @ plane[0] - plane[1] < -deeper][:, :2]
    if len(low) < 50:
        return target
    c = low.mean(0)
    _, _, axes = np.linalg.svd(low - c, full_matrices=False)
    along, across = (low - c) @ axes[0], (low - c) @ axes[1]
    bins = np.digitize(along, np.linspace(along.min(), along.max(), 21))
    widths = [np.ptp(across[bins == b]) for b in range(1, 21) if (bins == b).sum() > 3]
    if not widths or np.ptp(along) < 0.04 or np.ptp(along) < 2 * np.median(widths):
        return target
    yaw = (np.arctan2(axes[0][1], axes[0][0]) + np.pi / 2) % np.pi - np.pi / 2
    # Centre line beside the item, from the middle of each cross-section.
    mids = np.array([[np.mean(along[bins == b]), (across[bins == b].max() + across[bins == b].min()) / 2]
                     for b in range(1, 21) if (bins == b).sum() > 3])
    s = float((np.array(target.position[:2]) - c) @ axes[0])
    k = np.argsort(np.abs(mids[:, 0] - s))[:5]
    point = c + s * axes[0] + np.median(mids[k, 1]) * axes[1]
    return replace(target, crack_yaw=float(yaw), crack_width=float(np.median(widths)),
                   crack_point=tuple(map(float, point)))


def localize(cam: Camera, det: Detection, depth=None, stamp=0.0, id="", err=Errors()) -> GraspTarget:
    n, d, h = surface_under(cam, depth, det, ITEM_HEIGHT.get(det.label))

    def footprint(px):
        # The visible outline sits at about half the item's height.
        return cam.on_plane(px, n, d + h / 2) - n * h / 2

    q = footprint(det.corners)
    sides = (q[1] - q[0] + q[2] - q[3]) / 2, (q[2] - q[1] + q[3] - q[0]) / 2
    sizes = [float(np.linalg.norm(s)) for s in sides]
    axis = sides[int(np.argmax(sizes))]
    length, width = max(sizes), min(sizes)
    yaw = (np.arctan2(axis[1], axis[0]) + np.pi / 2) % np.pi - np.pi / 2

    pos = footprint(det.centre)[0]
    rng = np.linalg.norm(pos - cam.t)
    J = np.column_stack([footprint(det.centre + e)[0] - pos for e in np.eye(2)])
    view = (pos - cam.t) / rng
    along = view - n * (view @ n)    # depth error slides the point along the ground and up
    lift = np.array([0, 0, 1.0]) + along / max(abs(view @ n), 0.2)
    cov = (err.pixel ** 2 * J @ J.T + (err.depth_frac * rng) ** 2 * np.outer(lift, lift)
           + ((err.mount_angle * rng) ** 2 + err.mount_pos ** 2) * np.eye(3))
    yaw_std = float(np.hypot(err.pixel * np.linalg.norm(J, 2) * 1.4 / max(length, 1e-3), err.mount_angle))
    return GraspTarget(id, stamp, det.label, det.confidence, tuple(map(float, pos)), float(yaw),
                       length, width, tuple(map(float, n)), tuple(map(tuple, cov.tolist())), min(yaw_std, 1.5), h)


def combine(targets: list[GraspTarget], outlier=0.01) -> GraspTarget:
    """Merge several looks at one item from a stopped rover. Mounting error does not average out."""
    p = np.array([t.position for t in targets])
    ok = np.linalg.norm(p - np.median(p, 0), axis=1) < outlier
    ts = [t for t, k in zip(targets, ok) if k] or targets
    p = np.array([t.position for t in ts])
    z = np.mean([np.exp(2j * t.yaw) for t in ts])
    last = ts[-1]
    return GraspTarget(last.id, last.stamp, last.label, float(np.mean([t.confidence for t in ts])),
                       tuple(map(float, p.mean(0))), float((np.angle(z) / 2 + np.pi / 2) % np.pi - np.pi / 2),
                       float(np.median([t.length for t in ts])), float(np.median([t.width for t in ts])),
                       last.normal, last.cov, last.yaw_std, float(np.median([t.height for t in ts])))


def on_rover(cam: Camera, depth, det: Detection) -> bool:
    """True for a detection on the rover's own wheels or arms, which the mast camera always sees."""
    if depth is None:
        return False
    u, v = np.clip(det.centre.astype(int), 0, [cam.width - 1, cam.height - 1])
    z = float(depth[v, u])
    if not np.isfinite(z) or z <= 0:
        return False
    p = (cam.t + cam.rays(det.centre) * z)[0]
    return bool(p[0] < ROVER_FRONT and abs(p[1]) < ROVER_SIDE and p[2] > -BASE_Z + 0.03)


def plausible(t: GraspTarget) -> bool:
    length, width = MAX_SIZE.get(t.label, (np.inf, np.inf))
    return 0.006 < t.length < length and t.width < width
