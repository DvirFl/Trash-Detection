"""Where to stop so that every arm has work, and which arm takes which item. numpy only, no ROS.

`plan_stop` (or `best_stop` with a ready-made `Crew`) scores thousands of rover poses at once. For each pose it deals the items out to the least loaded arm
that reaches them, then keeps the pose that clears the most items per second of driving, looking and picking.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable, NamedTuple

import numpy as np

CELL = 0.02                          # m, raster of the reach areas. A cell counts if its corners are in reach
EXTENT = 1.00                        # m, half size of that raster around base_link


class Item(NamedTuple):
    id: str
    x: float
    y: float
    kind: str                        # gripper kind it needs
    value: float = 1.0               # chance that it is trash and still where the map says
    fresh: bool = True               # False: placed too long ago for an arm that works from memory ("r..." arms)


@dataclass(frozen=True)
class Motion:
    speed: float = 0.25              # m/s
    spin: float = 0.5                # rad/s
    per_move: float = 1.0            # s lost per drive or turn: speeding up, slowing down, steering the wheels
    look: float = 2.0                # s standing still before the arms start

    def time(self, pose, poses) -> np.ndarray:
        """Seconds to turn, drive straight (forwards or backwards) and turn to each of `poses`."""
        d = poses[:, :2] - np.asarray(pose[:2])
        dist, way = np.linalg.norm(d, axis=1), np.arctan2(d[:, 1], d[:, 0])
        away = dist > 0.01

        def turn(a):
            a = np.abs((a + np.pi) % (2 * np.pi) - np.pi)
            return np.where(a > np.radians(2), a / self.spin + self.per_move, 0.0)
        via = [turn(way + k - pose[2]) + turn(poses[:, 2] - way - k) for k in (0.0, np.pi)]
        return np.where(away, np.minimum(*via) + dist / self.speed + self.per_move, turn(poses[:, 2] - pose[2]))


@dataclass
class Stop:
    pose: tuple[float, float, float]
    jobs: dict[str, list[str]]       # arm -> item ids, those for the fitted gripper first
    travel: float                    # s
    work: float                      # s from arrival, after looking, until the rover may leave
    busy: dict[str, float] = field(default_factory=dict)       # s each arm still needs when the rover leaves
    grippers: dict[str, str] = field(default_factory=dict)     # what each arm holds afterwards


class Crew:
    """The arms: what they hold, how long they take and where they reach.

    fitted: {arm: gripper kind}. cycle: {(arm, kind): s per item, bin trip included}.
    change: {(arm, kind): s} for the gripper changes that are allowed.
    reach(arm, kind, (x, y) in base_link) -> bool. Called once per cell, then cached.
    shared: {(arm, kind): s} of each cycle in which arms on one side (last letter of the name) must take turns,
    because they cross each other's space on the way to the bin. Half a cycle unless given.
    drive_on: the rover may leave while arms are still over the bins, once none is at the ground.
    """

    def __init__(self, fitted: dict[str, str], cycle: dict, reach: Callable, change: dict | None = None,
                 shared: dict | None = None, drive_on=False):
        self.fitted, self.cycle, self.change, self.drive_on = dict(fitted), cycle, change or {}, drive_on
        self.shared = {o: c / 2 for o, c in cycle.items()} | (shared or {})
        self.arms = list(fitted)
        self.options = [(a, k) for a in self.arms for k in
                        dict.fromkeys([fitted[a], *(k for b, k in self.change if b == a)])]
        self.arm_of = np.array([self.arms.index(a) for a, _ in self.options])
        self.sides = np.array([[a[-1] == s for a in self.arms] for s in sorted({a[-1] for a in self.arms})])
        c = np.linspace(-EXTENT, EXTENT, round(2 * EXTENT / CELL) + 1).round(4)
        at = np.array([[[bool(reach(a, k, (float(x), float(y)))) for y in c] for x in c] for a, k in self.options])
        self.raster = at[:, 1:, 1:] & at[:, :-1, 1:] & at[:, 1:, :-1] & at[:, :-1, :-1]
        self.centres = c[:-1] + CELL / 2

    def reaches(self, at, kinds) -> np.ndarray:
        """[pose, item, option] for items at base_link positions `at` [pose, item, 2]."""
        ij = np.floor((at + EXTENT) / CELL).astype(int)
        inside = ((ij >= 0) & (ij < len(self.centres))).all(-1)
        ij = np.where(inside[..., None], ij, 0)
        hit = np.moveaxis(self.raster[:, ij[..., 0], ij[..., 1]], 0, -1) & inside[..., None]
        return hit & np.array([[k == q for _, q in self.options] for k in kinds])

    def can_reach(self, kind, xy) -> bool:
        """True if some arm can take this kind at base_link position `xy`, with the changes allowed."""
        return bool(self.reaches(np.asarray(xy, float)[None, None], [kind]).any())

    def anchors(self, kind, step=0.09) -> np.ndarray:
        """Spots in base_link where some arm takes this kind, spread over each area."""
        out = []
        for (_, k), r in zip(self.options, self.raster):
            if k == kind and r.any():
                p = self.centres[np.argwhere(r)]
                lo, hi = p.min(0), p.max(0)
                n = np.maximum(np.ceil((hi - lo) / step).astype(int), 1)
                mid = [lo[i] + (np.arange(n[i]) + 0.5) * (hi[i] - lo[i]) / n[i] for i in (0, 1)]
                g = np.stack(np.meshgrid(*mid), -1).reshape(-1, 2)
                ij = np.floor((g + EXTENT) / CELL).astype(int)
                out.append(g[r[ij[:, 0], ij[:, 1]]])
        return np.unique(np.concatenate(out).round(3), axis=0) if out else np.zeros((0, 2))

    def work(self, load, drops, last) -> np.ndarray:
        """Seconds until the rover may leave."""
        queue = (drops @ self.sides.T).max(-1)
        return np.maximum((load - last * self.drive_on).max(-1), queue - last.max(-1) * self.drive_on)

    def deal(self, can, cap, busy):
        """Give items to arms, the hardest to place first. Arms stop taking items at `cap` seconds.
        `busy` [pose, arm] is the work they start with. Returns owner [pose, item] (option index or -1), and per
        [pose, arm]: the load, the time on shared ground, and the length of the last bin trip."""
        P, N, O = can.shape
        load, drops, last = busy.copy(), np.zeros((P, len(self.arms))), np.zeros((P, len(self.arms)))
        held = np.tile([self.fitted[a] == k for a, k in self.options], (P, 1))
        cost = np.array([self.cycle[o] for o in self.options])
        share = np.array([self.shared[o] for o in self.options])
        swap = np.array([self.change.get(o, 0.0) for o in self.options])
        owner, rows = np.full((P, N), -1), np.arange(P)
        ways = can.sum(-1)
        order = np.argsort(np.where(ways == 0, 99, ways), axis=1, kind="stable")
        for j in order.T[:int((ways > 0).sum(1).max(initial=0))]:
            extra = cost + swap * ~held
            after = np.where(can[rows, j], load[:, self.arm_of] + extra, np.inf)
            o = after.argmin(1)
            ok = after[rows, o] <= cap
            r, o = rows[ok], o[ok]
            load[r, self.arm_of[o]] = after[r, o]
            drops[r, self.arm_of[o]] += share[o]
            last[r, self.arm_of[o]] = cost[o] / 2
            held[r, o] = True
            owner[r, j[ok]] = o
        return owner, load, drops, last


def best_stop(pose, items: list[Item], crew: Crew, motion: Motion = Motion(), busy: dict | None = None,
              allowed: Callable | None = None, horizon=2.5, keep=40, lonely=0.5, seed=0) -> Stop | None:
    """The best next stop, or None if no arm can reach any item from an allowed pose.

    pose: (x, y, heading) in the map frame, like the items. busy: {arm: s until it is free}.
    allowed(poses [n, 3]) -> bool [n]: keep off curbs, posts and items that must not be driven over.
    lonely: extra value of an item with no neighbours. Left behind, it would cost a stop of its own.
    """
    kinds_ok = {k for _, k in crew.options}
    items = sorted((i for i in items if i.kind in kinds_ok), key=lambda i: np.hypot(i.x - pose[0], i.y - pose[1]))
    if not items:
        return None
    near = [i for i in items if np.hypot(i.x - pose[0], i.y - pose[1]) < horizon][:80] or items[:10]
    xy, kinds = np.array([(i.x, i.y) for i in near]), [i.kind for i in near]
    gap = np.linalg.norm(xy[:, None] - xy, axis=-1)
    value = np.array([i.value for i in near]) * (1 + lonely / (gap < 0.35).sum(1))
    usable_by = np.array([[i.fresh or a[0] != "r" for a, _ in crew.options] for i in near])
    start = np.array([max((busy or {}).get(a, 0.0), 0.0) for a in crew.arms])
    caps = np.unique([n * c for c in crew.cycle.values() for n in (1, 2, 3, 5)] + [60.0]) * 1.01
    caps = np.concatenate([caps, [c + s for s in set(crew.change.values()) for c in (20.0, 40.0)]])

    def score(poses):
        """Best rate over the caps for each pose, with the cap that gives it."""
        c, s = np.cos(poses[:, 2]), np.sin(poses[:, 2])
        d = xy[None] - poses[:, None, :2]
        at = np.stack([d[..., 0] * c[:, None] + d[..., 1] * s[:, None], d[..., 1] * c[:, None] - d[..., 0] * s[:, None]], -1)
        can = crew.reaches(at, kinds) & usable_by
        travel = motion.time(pose, poses) + motion.look
        begin = np.maximum(start - travel[:, None], 0)
        best, pick = np.zeros(len(poses)), np.zeros(len(poses))
        for cap in caps:
            owner, *times = crew.deal(can, cap, begin)
            r = ((owner >= 0) * value).sum(1) / (travel + crew.work(*times))
            pick = np.where(r > best, cap, pick)
            best = np.maximum(best, r)
        return best, pick, can, travel, begin

    def usable(poses):
        return poses if allowed is None else poses[allowed(poses)]

    turns = np.radians(np.arange(0, 360, 30)) + pose[2]
    cands = [np.asarray(pose, float)[None]]
    for i in near[:20]:
        a = crew.anchors(i.kind)
        h = np.repeat(turns, len(a))
        a = np.tile(a, (len(turns), 1))
        cands.append(np.column_stack([i.x - np.cos(h) * a[:, 0] + np.sin(h) * a[:, 1],
                                      i.y - np.sin(h) * a[:, 0] - np.cos(h) * a[:, 1], h]))
    poses = usable(np.concatenate(cands))
    rng = np.random.default_rng(seed)
    for spread in (1.0, 0.4, 0.0):                         # coarse, then nudge the best ones
        if not len(poses):
            return None
        best, cap, can, travel, begin = score(poses)
        if spread:
            top = poses[np.argsort(-best)[:keep]]
            nudge = rng.normal(0, 1, (len(top), 12, 3)) * [0.05, 0.05, 0.12] * spread
            poses = np.concatenate([top, usable((top[:, None] + nudge).reshape(-1, 3))])
    i = int(best.argmax())
    if best[i] <= 0:
        return None
    owner, *times = crew.deal(can[i:i + 1], cap[i], begin[i:i + 1])
    work = float(crew.work(*times)[0])
    jobs, grippers = {a: [] for a in crew.arms}, dict(crew.fitted)
    for o, (a, k) in enumerate(crew.options):              # the fitted kind is the arm's first option
        ids = [near[j].id for j in np.flatnonzero(owner[0] == o)]
        if ids:
            jobs[a] += ids
            grippers[a] = k
    busy = {a: max(0.0, float(t) - work) for a, t in zip(crew.arms, times[0][0])}
    return Stop(tuple(map(float, poses[i])), jobs, float(travel[i] - motion.look), work, busy, grippers)


_crews: dict = {}


def crew_for(reach: Callable, cycle: dict, fitted: dict | None = None, change: dict | None = None, shared: dict | None = None,
             drive_on=False) -> Crew:
    """A Crew, kept for the next call with the same arguments."""
    if fitted is None:
        fitted = {}
        for a, k in cycle:
            fitted.setdefault(a, k)
    key = reach, *(tuple(sorted((d or {}).items())) for d in (fitted, cycle, change, shared)), drive_on
    if key not in _crews:
        _crews[key] = Crew(fitted, cycle, _sampled(reach), change, shared, drive_on)
    return _crews[key]


def plan_stop(pose, items, reach: Callable, cycle: dict, busy: dict | None = None, *, fitted: dict | None = None,
              change: dict | None = None, shared: dict | None = None, drive_on=False, **kw) -> Stop | None:
    """`best_stop` with plain arguments. items: (id, x, y, kind) or (id, x, y, kind, value) tuples.

    fitted: {arm: kind} now held, by default each arm's first kind in `cycle`. Pass `Stop.grippers` to the next call.
    Keep passing the same `reach` function: its areas are sampled once (about 1 s) and kept.
    """
    crew = crew_for(reach, cycle, fitted, change, shared, drive_on)
    return best_stop(pose, [Item(*i) for i in items], crew, busy=busy, **kw)


_samples: dict = {}


def _sampled(reach):
    """`reach` with its answers kept, so that a change of gripper does not sample it again."""
    seen = _samples.setdefault(reach, {})

    def ask(arm, kind, xy):
        k = arm, kind, *xy
        if k not in seen:
            seen[k] = bool(reach(arm, kind, xy))
        return seen[k]
    return ask
