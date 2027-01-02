"""Coverage lanes, A* around obstacles, and drive commands within the OSR's limits."""
from __future__ import annotations

import heapq
from dataclasses import dataclass

import numpy as np

from .terrain import TerrainMap

MIN_RADIUS = 0.45                    # m, osr_control RoverKinematics


@dataclass(frozen=True)
class Command:
    """`spin` turns on the spot, positive to the left. ros_node.py maps it to the OSR's command."""
    v: float = 0.0
    w: float = 0.0
    spin: float = 0.0


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def lanes(polygon, spacing=0.75, margin=0.45, step=0.25) -> np.ndarray:
    """Back-and-forth waypoints over a convex polygon, along its longest side."""
    p = np.asarray(polygon, float)
    e = np.roll(p, -1, 0) - p
    a = np.arctan2(*e[np.argmax((e ** 2).sum(1))][::-1])
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    q = p @ R
    lo, hi = q[:, 1].min() + margin, q[:, 1].max() - margin
    n = max(1, int(np.ceil((hi - lo) / spacing)) + 1) if hi > lo else 1
    out = []
    for i, y in enumerate(np.linspace(lo, hi, n) if n > 1 else [(lo + hi) / 2]):
        xs = []
        for (x0, y0), (x1, y1) in zip(q, np.roll(q, -1, 0)):
            if (y0 <= y) != (y1 <= y):
                xs.append(x0 + (y - y0) * (x1 - x0) / (y1 - y0))
        a0, a1 = min(xs) + margin, max(xs) - margin
        if a1 <= a0:
            continue
        x = np.linspace(a0, a1, max(2, int((a1 - a0) / step) + 1))
        out.append(np.column_stack([x if i % 2 == 0 else x[::-1], np.full(len(x), y)]))
    return np.concatenate(out) @ R.T


# Outer wheel edges of the OSR in base_link: back, front, half width.
FOOTPRINT = (-0.39, 0.36, 0.30)
CLEARANCE = 0.36                     # for the rover's centre when driving past something


def safe(grid: TerrainMap, pose, cmd: Command, horizon=1.0) -> bool:
    """True if the wheels do not run into more blocked cells than they touch now."""
    b, f, w = FOOTPRINT
    pts = np.stack(np.meshgrid(np.arange(b, f + 0.03, 0.04), np.arange(-w, w + 0.03, 0.04)), -1).reshape(-1, 2)
    state = grid.state()

    def hits(q):
        c, s = np.cos(q[2]), np.sin(q[2])
        ij = grid.index(pts @ np.array([[c, s], [-s, c]]) + q[:2])
        ij = np.unique(ij[grid.inside(ij)], axis=0)
        return int((state[tuple(ij.T)] == 1).sum())
    now = hits(pose)
    for t in (horizon / 2, horizon):
        turn = (cmd.spin if cmd.v == 0 else cmd.w) * t
        a = pose[2] + turn / 2
        if hits((pose[0] + cmd.v * t * np.cos(a), pose[1] + cmd.v * t * np.sin(a), pose[2] + turn)) > now:
            return False
    return True


def astar(grid: TerrainMap, start, goal, radius=CLEARANCE) -> np.ndarray | None:
    """Shortest path for the rover's centre. Unknown cells cost more but are allowed."""
    bad = grid.blocked(radius)
    cost = 1.0 + 1.0 * (grid.state() < 0)
    s, g = tuple(grid.index(start)), tuple(grid.index(goal))
    if not (grid.inside(np.array(s)) and grid.inside(np.array(g))) or bad[g]:
        return None
    best, came, heap = {s: 0.0}, {}, [(0.0, s)]
    while heap:
        _, c = heapq.heappop(heap)
        if c == g:
            path = [np.asarray(goal, float)]
            while c in came:
                c = came[c]
                path.append(grid.centre(c))
            return np.array(path[::-1])
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                n = c[0] + dx, c[1] + dy
                if n == c or not (0 <= n[0] < bad.shape[0] and 0 <= n[1] < bad.shape[1]):
                    continue
                if bad[n] and not bad[s]:      # when starting too close, allow driving out
                    continue
                d = best[c] + np.hypot(dx, dy) * cost[n] * (20 if bad[n] else 1)
                if d < best.get(n, np.inf):
                    best[n], came[n] = d, c
                    heapq.heappush(heap, (d + np.hypot(n[0] - g[0], n[1] - g[1]), n))
    return None


def steer(bearing: float, distance: float, v_max: float, turn_on_spot=np.radians(25)) -> Command:
    """Drive to a point given in polar form, turning on the spot when it is far off to the side."""
    if abs(bearing) > turn_on_spot:
        return Command(spin=float(np.clip(1.5 * bearing, -0.6, 0.6)))
    v = float(np.clip(0.8 * distance, 0.05, v_max))
    k = np.clip(2 * np.sin(bearing) / max(distance, 0.1), -1 / MIN_RADIUS, 1 / MIN_RADIUS)
    return Command(v=v, w=float(v * k))


def follow(pose, path, v_max=0.25, lookahead=0.35) -> Command:
    path = np.asarray(path)
    d = np.linalg.norm(path - pose[:2], axis=1)
    i = int(np.argmin(d))
    while i < len(path) - 1 and d[i] < lookahead:
        i += 1
    dx, dy = path[i] - pose[:2]
    return steer(float(wrap(np.arctan2(dy, dx) - pose[2])), float(np.hypot(dx, dy)), v_max)


def go_to(pose, goal, v_max=0.25, near=0.03, square=np.radians(2)) -> Command | None:
    """Turn, drive straight forwards or backwards, turn: the move that crew.Motion times. None once there."""
    d = np.asarray(goal[:2]) - pose[:2]
    dist, last = float(np.hypot(*d)), float(wrap(goal[2] - pose[2]))

    def spin(a):
        return Command(spin=float(np.clip(1.5 * a, -0.5, 0.5) + 0.04 * np.sign(a)))
    if dist < near:
        return None if abs(last) < square else spin(last)
    ahead = float(wrap(np.arctan2(d[1], d[0]) - pose[2]))
    back = float(wrap(ahead + np.pi))
    way, a = (1, ahead) if abs(ahead) <= abs(back) else (-1, back)
    if abs(a) > (np.radians(6) if dist > 0.15 else np.radians(12)):
        return spin(a)
    v = float(np.clip(0.8 * dist, 0.04, v_max))
    return Command(v=way * v, w=float(v * np.clip(2 * np.sin(a) / max(dist, 0.1), -1 / MIN_RADIUS, 1 / MIN_RADIUS)))


@dataclass(frozen=True)
class PickZone:
    """Rectangle on the ground in base_link: centre and half sizes."""
    x: float = 0.50
    y: float = 0.0
    dx: float = 0.035
    dy: float = 0.05

    def contains(self, p) -> bool:
        return abs(p[0] - self.x) < self.dx and abs(p[1] - self.y) < self.dy


def rect(x0, x1, y0, y1) -> PickZone:
    return PickZone((x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2, (y1 - y0) / 2)


class Reach:
    """Ground areas in base_link that the arms reach, from `design.AREAS` of the arm package less a margin.

    Front areas are in the mast camera's view. Rear areas are not: items there are known from the map.
    """

    def __init__(self, front: dict[str, PickZone], default: PickZone, far=None, rear=None):
        self.front, self.default, self.far, self.rear = front, default, far or {}, rear or {}

    def zone(self, label) -> PickZone:
        return self.front.get(label, self.default)

    def in_front(self, label, p) -> bool:
        return self.zone(label).contains(p) or any(z.contains(p) for z in self.far.get(label, ()))

    def in_rear(self, label, p) -> bool:
        return any(z.contains(p) for z in self.rear.get(label, ()))

    def dock_zones(self, label) -> list[PickZone]:
        """Places inside the front area where the rover may put the item. The middle comes first."""
        z = self.zone(label)
        dx, dy = min(z.dx, 0.035), min(z.dy, 0.05)
        xs = [z.x] if z.dx < 0.06 else [z.x, z.x - z.dx + dx, z.x + z.dx - dx]
        return [PickZone(x, z.y + k * (z.dy - dy), dx, dy) for k in (0, -0.5, 0.5, -1, 1) for x in xs]



TWEEZER = ("cigarette_butt", "bottle_cap", "stick")
_AREAS = dict(front={**{k: rect(0.42, 0.58, -0.38, 0.38) for k in TWEEZER}, "bottle": rect(0.455, 0.50, -0.38, 0.38)},
              default=rect(0.47, 0.58, -0.38, 0.38))
_FAR = {k: (rect(0.58, 0.665, 0.08, 0.20), rect(0.58, 0.665, -0.20, -0.08)) for k in TWEEZER}
_REAR = {k: (rect(-0.28, -0.12, 0.34, 0.43), rect(-0.28, -0.12, -0.43, -0.34)) for k in TWEEZER}
REACH = Reach(**_AREAS, far=_FAR)                     # two front arms, the recommended build
REACH_NO_FAR = Reach(**_AREAS)
REACH_FOUR_ARMS = Reach(**_AREAS, far=_FAR, rear=_REAR)


def stop_pose(pose, xy, zone: PickZone) -> np.ndarray:
    """Where the rover ends up if it drives straight at an item and docks with it in `zone`."""
    dx, dy = np.asarray(xy) - pose[:2]
    d = np.hypot(dx, dy)
    h = np.arctan2(dy, dx) - np.arcsin(np.clip(zone.y / max(d, abs(zone.y), 1e-6), -1, 1))
    c, s = np.cos(h), np.sin(h)
    return np.array([xy[0] - c * zone.x + s * zone.y, xy[1] - s * zone.x - c * zone.y, h])


def dock(target_xy, zone=PickZone(), v_max=0.15) -> Command:
    """Bring an item (base_link) into the pick zone."""
    x, y = target_xy
    if zone.contains((x, y)):
        return Command()
    d = np.hypot(x, y)
    bearing = np.arctan2(y, x) - np.arcsin(np.clip(zone.y / max(d, abs(zone.y), 1e-6), -1, 1))
    ahead = d - np.hypot(zone.x, zone.y)
    near = abs(ahead) < 2 * zone.dx
    if abs(bearing) > (np.radians(5) if near else np.radians(20)):
        return Command(spin=float(np.clip(1.5 * bearing, -0.5, 0.5)) + 0.05 * np.sign(bearing))
    if ahead < 0:
        return Command(v=float(np.clip(0.8 * ahead, -0.10, -0.03)))
    return Command(v=float(np.clip(0.8 * ahead, 0.03, v_max)),
                   w=float(np.clip(0.8 * ahead, 0.03, v_max) * np.clip(2 * np.sin(bearing) / d, -2.2, 2.2)))
