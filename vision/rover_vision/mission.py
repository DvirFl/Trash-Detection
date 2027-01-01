"""Search, approach, look, grasp. One step per camera frame, no ROS and no hardware calls."""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from enum import Enum, auto

import numpy as np

from .camera import BASE_Z, Camera
from .detect import Detector
from .fleet import Fleet
from .garbage_map import GarbageMap, to_base, to_map
from .learn import SampleLog
from .localize import combine, localize, on_rover, plausible
from .plan import CLEARANCE, Command, PickZone, astar, dock, follow, lanes, safe
from .terrain import TerrainMap
from .types import GraspResult, GraspTarget, Outcome


class Mode(Enum):
    SEARCH = auto()
    APPROACH = auto()
    LOOK = auto()
    GRASP = auto()
    DONE = auto()


@dataclass
class Step:
    command: Command = field(default_factory=Command)
    grasp: GraspTarget | None = None      # set once, when the arm should act


class Mission:
    def __init__(self, camera: Camera, detector: Detector, area, name="rover1", fleet_port=None,
                 log: SampleLog | None = None, zone=PickZone(), looks=5, detour=1.6, speed=0.25):
        self.cam, self.detect, self.zone, self.n_looks = camera, detector, zone, looks
        self.detour, self.speed, self.log = detour, speed, log
        area = np.asarray(area, float)
        self.terrain = TerrainMap((*(area.min(0) - 1.0), *(area.max(0) + 1.0)))
        self.map = GarbageMap(name)
        self.fleet = Fleet(self.map, fleet_port) if fleet_port else None
        self.todo = lanes(area)
        self.mode, self.goal, self.looks, self.path = Mode.SEARCH, None, [], None
        self.sent: GraspTarget | None = None
        self.started = self.look_frames = 0
        self.skipped: dict[str, float] = {}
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
                 if now - self.skipped.get(t.id, -1e9) > 120
                 and (self.fleet is None or self.fleet.free(t, now))]
        for d, t in sorted(items, key=lambda i: i[0]):
            if d > self.detour and len(self.todo):
                break
            if self.fleet is None or self.fleet.claim(t, now):
                return t
        return None

    def _search(self, pose, now) -> Command:
        item = self._next_item(pose, now)
        if item is not None:
            self.goal, self.path = item.id, None
            self._set(Mode.APPROACH, now)
            return Command()
        while len(self.todo) and np.linalg.norm(self.todo[0] - pose[:2]) < 0.36:   # at least the lookahead
            self.todo, self.path = self.todo[1:], None
        if not len(self.todo):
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
            self.skipped[self.goal] = now
            self._set(Mode.SEARCH, now)
            return Command()
        p = to_base(pose, t.xy)
        if self.zone.contains(p):
            self.looks, self.look_frames = [], 0
            self._set(Mode.LOOK, now)
            return Command()
        return dock(p, self.zone)

    def _look(self, pose, targets, now) -> GraspTarget | None:
        """Gather several views while stopped. Only the camera decides the grasp, never the map."""
        t = self.map.tracks.get(self.goal)
        self.look_frames += 1
        if t is not None and targets:
            p = to_base(pose, t.xy)
            near = min(targets, key=lambda g: np.linalg.norm(np.array(g.position[:2]) - p))
            if np.linalg.norm(np.array(near.position[:2]) - p) < 0.06:
                self.looks.append(near)
        if len(self.looks) >= self.n_looks:
            self.sent = replace(combine(self.looks), id=self.goal, stamp=now)
            self._set(Mode.GRASP, now)
            return self.sent
        if t is None or self.look_frames > 3 * self.n_looks:
            self.skipped[self.goal] = now
            self._set(Mode.SEARCH, now)
        return None

    def step(self, image, depth, pose, now: float) -> Step:
        """`pose` is the rover in the map frame: x, y, heading."""
        if self.mode == Mode.GRASP:           # the arm is in view and moving, so do not map
            return Step()
        dets = [d for d in self.detect(image) if not on_rover(self.cam, depth, d)]
        targets = [localize(self.cam, d, depth, now) for d in dets]
        targets = [t for t in targets if plausible(t) and np.hypot(*t.position[:2]) < 1.5]
        self.last = image, dets
        if self.log:
            self.log.frame(image, dets, now)
        if depth is not None:
            self.terrain.update(self.cam, depth, pose)
        self.map.observe(pose, targets, self.visible, now)
        if self.fleet:
            self.fleet.sync(now)
        if self.mode == Mode.LOOK:
            return Step(grasp=self._look(pose, targets, now))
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
            self.skipped[self.goal] = now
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
        """Called by the arm. After a miss the item stays on the map and gets a fresh look."""
        self.map.result(r.target_id, r.outcome, r.stamp)
        if self.log and self.last and self.sent and self.last[1]:
            px = self.cam.project(np.array(self.sent.position))[0][0]
            det = min(self.last[1], key=lambda d: np.linalg.norm(d.centre - px))
            self.log.grasp(self.last[0], det, r.outcome, self.last[1], r.stamp)
        if r.outcome == Outcome.UNREACHABLE:
            self.skipped[r.target_id] = r.stamp
        self.sent = None
        self._set(Mode.SEARCH, r.stamp)
