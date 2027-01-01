"""Search, approach, look, grasp. One step per camera frame, no ROS and no hardware calls."""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from enum import Enum, auto

import numpy as np

from .camera import BASE_Z, Camera
from .detect import Detector
from .fleet import Fleet
from .garbage_map import GarbageMap, recall, to_base
from .learn import SampleLog
from .localize import combine, find_filter, localize, on_rover, plausible
from .plan import CLEARANCE, REACH, Command, Reach, astar, dock, follow, lanes, safe, stop_pose
from .terrain import TerrainMap
from .types import GraspBatch, GraspResult, GraspTarget, Outcome


class Mode(Enum):
    SEARCH = auto()
    APPROACH = auto()
    LOOK = auto()
    GRASP = auto()
    DONE = auto()


@dataclass
class Step:
    command: Command = field(default_factory=Command)
    batch: GraspBatch | None = None       # set once, when the arms should act


class Mission:
    def __init__(self, camera: Camera, detector: Detector, area, name="rover1", fleet_port=None,
                 log: SampleLog | None = None, reach: Reach = REACH, looks=5, detour=1.6, speed=0.25):
        self.cam, self.detect, self.reach, self.n_looks = camera, detector, reach, looks
        self.detour, self.speed, self.log = detour, speed, log
        area = np.asarray(area, float)
        self.terrain = TerrainMap((*(area.min(0) - 1.0), *(area.max(0) + 1.0)))
        self.map = GarbageMap(name)
        self.fleet = Fleet(self.map, fleet_port) if fleet_port else None
        self.todo = lanes(area)
        self.mode, self.goal, self.looks, self.path = Mode.SEARCH, None, {}, None
        self.pending: dict[str, GraspTarget] = {}      # sent to the arms, no result yet
        self.started = self.look_frames = 0
        self.skipped: dict[str, float] = {}            # track id -> time to try again
        self.second_round, self.zone = False, None     # zone: where the goal should lie when the rover stops
        self.last = None
        self.escape, self.progress = (Command(), 0), (0, 0.0)     # (command, frames left), (waypoints left, since)

    def visible(self, xy_base) -> np.ndarray:
        p = np.column_stack([xy_base, np.full(len(xy_base), -BASE_Z)])
        return self.cam.sees(p) & (np.linalg.norm(p - self.cam.t, axis=1) < 1.4)

    def _set(self, mode, now):
        self.mode, self.started = mode, now

    def _next_item(self, pose, now):
        xy = np.array(pose[:2])
        items = [(np.linalg.norm(t.xy - xy), t) for t in self.map.confirmed()
                 if now >= self.skipped.get(t.id, 0)
                 and (self.fleet is None or self.fleet.free(t, now))]
        near = [(d, t) for d, t in items if d <= self.detour] or ([] if len(self.todo) else items)
        plans = [(*self._best_stop(pose, t, items), d, t) for d, t in near]
        for _, zone, _, t in sorted(plans, key=lambda p: -p[0] / (0.5 + p[2])):
            if self.fleet is None or self.fleet.claim(t, now):
                self.zone = zone
                return t
        return None

    def _best_stop(self, pose, t, items):
        """Where to put this item in front of the arms so that most other items are in reach as well."""
        labels, xy = [o.label for _, o in items], np.array([o.xy for _, o in items])
        best = 0, None
        for zone in self.reach.dock_zones(t.label):
            at = to_base(stop_pose(pose, t.xy, zone), xy)
            n = sum(self.reach.in_front(k, p) or self.reach.in_rear(k, p) for k, p in zip(labels, at))
            if n > best[0]:
                best = n, zone
        return best if best[1] else (1, self.reach.dock_zones(t.label)[0])

    def _search(self, pose, now) -> Command:
        item = self._next_item(pose, now)
        if item is not None:
            self.goal, self.path = item.id, None
            self._set(Mode.APPROACH, now)
            return Command()
        while len(self.todo) and np.linalg.norm(self.todo[0] - pose[:2]) < 0.36:   # at least the lookahead
            self.todo, self.path = self.todo[1:], None
        if not len(self.todo):
            if self.skipped and not self.second_round:       # the way may be clear now, or the angle better
                self.skipped, self.second_round = {}, True
            else:
                self._set(Mode.DONE, now)
            return Command()
        blocked = self.terrain.blocked(CLEARANCE)
        line = np.vstack([pose[:2], self.todo[:4]])
        line = np.concatenate([np.linspace(a, b, 2 + int(np.linalg.norm(b - a) / 0.05)) for a, b in zip(line, line[1:])])
        if self.path is None and not blocked[tuple(self.terrain.index(line).T)].any():
            return follow(pose, np.vstack([pose[:2], self.todo[:4]]), self.speed)
        return self._detour(pose, blocked)

    def _detour(self, pose, blocked) -> Command:
        """Plan around obstacles to the next reachable waypoint, and keep that path while it is clear."""
        if self.path is None or blocked[tuple(self.terrain.index(self.path[1:]).T)].any():
            self.path = None
            while len(self.todo) and self.path is None:
                self.path = astar(self.terrain, pose[:2], self.todo[0])
                if self.path is None or len(self.path) < 2:
                    self.todo, self.path = self.todo[1:], None
            if self.path is None:
                return Command()
        return follow(pose, self.path, 0.6 * self.speed, lookahead=0.2)

    def _approach(self, pose, now) -> Command:
        t = self.map.tracks.get(self.goal)
        if t is None or not t.open or now - self.started > 60:
            self.skipped[self.goal] = now + 120
            self._set(Mode.SEARCH, now)
            return Command()
        p = to_base(pose, t.xy)
        if self.zone.contains(p):
            self.looks, self.look_frames = {}, 0
            self._set(Mode.LOOK, now)
            return Command()
        return dock(p, self.zone)

    def _look(self, pose, seen, now) -> GraspBatch | None:
        """Gather several views while stopped, for every item in front of the arms. `seen` pairs this frame's map
        tracks with their targets. Items beside the rear arms come from the map, marked `from_memory`."""
        self.look_frames += 1
        for track, target in seen:
            if track.open and self.reach.in_front(track.label, target.position):
                self.looks.setdefault(track.id, []).append(target)
        done = len(self.looks.get(self.goal, ())) >= self.n_looks
        if not done and self.look_frames <= 3 * self.n_looks:
            return None
        need = (self.n_looks + 1) // 2
        ready = [replace(combine(v), id=i, stamp=now, label=self.map.tracks[i].label) for i, v in self.looks.items()
                 if len(v) >= need and self.map.tracks[i].open
                 and (self.fleet is None or self.fleet.claim(self.map.tracks[i], now))]
        if not ready:
            self.skipped[self.goal] = now + 120
            self._set(Mode.SEARCH, now)
            return None
        for t in self.map.confirmed():
            if t.target and not t.remote and self.reach.in_rear(t.label, to_base(pose, t.xy)) \
                    and (self.fleet is None or self.fleet.claim(t, now)):
                ready.append(replace(recall(t, pose), id=t.id, stamp=now))
        self.pending = {t.id: t for t in ready}
        self._set(Mode.GRASP, now)
        return GraspBatch(f"{self.map.name}-{now:.3f}", now, ready)

    def step(self, image, depth, pose, now: float) -> Step:
        """`pose` is the rover in the map frame: x, y, heading."""
        if self.mode == Mode.GRASP:           # never drive or map while an arm may be moving
            return Step()
        dets = [d for d in self.detect(image) if not on_rover(self.cam, depth, d)]
        targets = [find_filter(self.cam, image, d, localize(self.cam, d, depth, now)) for d in dets]
        targets = [t for t in targets if plausible(t) and np.hypot(*t.position[:2]) < 1.5]
        self.last = image, dets
        if self.log:
            self.log.frame(image, dets, now)
        if depth is not None:
            self.terrain.update(self.cam, depth, pose)
        seen = self.map.observe(pose, targets, self.visible, now)
        if self.fleet:
            self.fleet.sync(now)
        if self.mode == Mode.LOOK:
            return Step(batch=self._look(pose, seen, now))
        cmd = {Mode.SEARCH: self._search, Mode.APPROACH: self._approach}.get(
            self.mode, lambda *_: Command())(pose, now)
        return Step(self._guard(pose, cmd, now))

    def _guard(self, pose, cmd, now) -> Command:
        """Last check before the wheels. Replaces a command that would hit something, and holds the
        replacement for a few frames so that the rover does not rock back and forth."""
        if self.mode != Mode.SEARCH or self.progress[0] != len(self.todo):
            self.progress = len(self.todo), now
        elif now - self.progress[1] > 45 and len(self.todo):
            self.todo, self.path = self.todo[1:], None            # cannot reach this waypoint
        held, left = self.escape
        if left and self.mode == Mode.SEARCH and safe(self.terrain, pose, held):
            self.escape = held, left - 1
            return held
        self.escape = Command(), 0
        if cmd == Command() or safe(self.terrain, pose, cmd):
            return cmd
        if self.mode == Mode.APPROACH:
            self.skipped[self.goal] = now + 20
            self._set(Mode.SEARCH, now)
        elif len(self.todo) > 1:
            self.todo = self.todo[1:] if self.path is not None else self.todo
            self.path = None
        turn = 0.4 * (np.sign(cmd.spin or cmd.w) or 1)
        for c, n in ((Command(v=-0.1), 4), (Command(v=0.1), 4), (Command(spin=turn), 6), (Command(spin=-turn), 12)):
            if safe(self.terrain, pose, c):
                self.escape = c, n
                return c
        return Command()

    def on_grasp_result(self, r: GraspResult):
        """Called by the arms, once per target. A missed item stays on the map and gets a fresh look.
        The rover moves on when every target has a result."""
        target = self.pending.pop(r.target_id, None)
        if target is None:
            return
        self.map.result(r.target_id, r.outcome, r.stamp)
        if self.log and self.last and self.last[1] and not target.from_memory:
            px = self.cam.project(np.array(target.position))[0][0]
            det = min(self.last[1], key=lambda d: np.linalg.norm(d.centre - px))
            self.log.grasp(self.last[0], det, r.outcome, self.last[1], r.stamp)
        if r.outcome == Outcome.UNREACHABLE:
            self.skipped[r.target_id] = r.stamp + 120
        if not self.pending:
            self._set(Mode.SEARCH, r.stamp)
