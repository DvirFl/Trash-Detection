"""Search, approach, look, grasp. One step per camera frame, no ROS and no hardware calls."""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from enum import Enum, auto
from functools import partial

import numpy as np

from .camera import BASE_Z, Camera
from .crew import Item, best_stop, crew_for
from .detect import Detector
from .fleet import Fleet
from .garbage_map import GarbageMap, recall, to_base, to_map
from .learn import SampleLog
from .localize import combine, find_filter, localize, on_rover, plausible
from .plan import CLEARANCE, REACH, Command, Reach, astar, dock, follow, go_to, lanes, safe, stop_pose, wrap
from .terrain import TerrainMap
from .trust import AVOID, Trust, Verdict
from .types import GraspBatch, GraspResult, GraspTarget, Outcome


MEMORY = 3.0                         # m of driving after which a position is too old for a blind grab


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
                 log: SampleLog | None = None, reach: Reach = REACH, looks=5, detour=1.6, speed=0.25,
                 crew: dict | None = None, kind_of=None, trust: Trust | None = None, scan_first=False, lane_spacing=0.75,
                 fleet=None, sight=1.5):
        """crew: arguments of `crew.crew_for`, to share stops between all arms; `reach` is then unused.
        kind_of(label, width, height): the gripper kind an item needs, from the arm package.
        trust: when to grab, look closer or leave; without it every confirmed item is grabbed.
        scan_first: drive all lanes once before the first pick. fleet: a function that makes a Fleet from the map.
        sight: m ahead of base_link up to which detections count. About 1.7 at the camera's full resolution (`detect.FarNear`)."""
        self.cam, self.detect, self.reach, self.n_looks = camera, detector, reach, looks
        self.sight = sight
        self.detour, self.speed, self.log = detour, speed, log
        area = np.asarray(area, float)
        self.terrain = TerrainMap((*(area.min(0) - 1.0), *(area.max(0) + 1.0)))
        self.map = GarbageMap(name)
        self.fleet = fleet(self.map) if fleet else Fleet(self.map, fleet_port) if fleet_port else None
        self.todo = lanes(area, lane_spacing)
        self.crew, self.kind_of, self.trust, self.scan_first = dict(crew) if crew else None, kind_of, trust, scan_first
        self.stop, self.arm_busy = None, {}            # the planned stop, and when each arm is free again
        self.travel, self.before = 0.0, None           # m driven so far, and the last odometry pose
        self.shift = np.zeros(3)                       # odometry frame -> map frame
        self.left: set[str] = set()                    # track ids judged not worth a grab
        self.mode, self.goal, self.looks, self.path = Mode.SEARCH, None, {}, None
        self.pending: dict[str, GraspTarget] = {}      # sent to the arms, no result yet
        self.started = self.look_frames = 0
        self.skipped: dict[str, float] = {}            # track id -> time to try again
        self.second_round, self.zone = False, None     # zone: where the goal should lie when the rover stops
        self.last = None
        self.escape, self.progress = (Command(), 0), (0, 0.0)     # (command, frames left), (waypoints left, since)

    def visible(self, xy_base) -> np.ndarray:
        p = np.column_stack([xy_base, np.full(len(xy_base), -BASE_Z)])
        return self.cam.sees(p) & (np.linalg.norm(p - self.cam.t, axis=1) < self.sight - 0.1)

    def _set(self, mode, now):
        self.mode, self.started = mode, now

    def _wanted(self, now):
        return [t for t in self.map.confirmed() if now >= self.skipped.get(t.id, 0) and t.label not in AVOID
                and t.id not in self.left and t.id not in self.pending and (self.fleet is None or self.fleet.free(t, now))]

    def _fresh(self, t) -> bool:
        """Seen recently enough to be grabbed from memory: drift is about 2% of the way, and 6 cm is the limit."""
        return self.travel - t.seen_at < MEMORY

    def _kind(self, t) -> str:
        return self.kind_of(t.label, t.target.width, t.target.height)

    def _next_stop(self, pose, now):
        """The stop that gives the arms the most work per second, on ground that is clear all the way there."""
        tracks = {t.id: t for t in self._wanted(now) if t.target}
        if not tracks:
            return None
        blocked = self.terrain.blocked(CLEARANCE)

        def free(poses):
            ij = self.terrain.index(poses[:, :2])
            inside = self.terrain.inside(ij)
            ij = np.where(inside[:, None], ij, 0)
            return inside & ~blocked[ij[:, 0], ij[:, 1]]

        def straight(poses):
            line = pose[:2] + np.linspace(0, 1, 12)[:, None, None] * (poses[:, :2] - pose[:2])
            ij = self.terrain.index(line)
            inside = self.terrain.inside(ij)
            ij = np.where(inside[..., None], ij, 0)
            return (inside & ~blocked[ij[..., 0], ij[..., 1]]).all(0)
        items = [Item(t.id, *map(float, t.xy), self._kind(t), t.probability, self._fresh(t)) for t in tracks.values()]
        plan = partial(best_stop, pose, items, crew_for(**self.crew), busy={a: t - now for a, t in self.arm_busy.items()},
                       **({"horizon": self.detour} if len(self.todo) else {}))
        stop, self.path = plan(allowed=straight), None
        if stop is None and (stop := plan(allowed=free)):           # something is in the way: drive around it
            self.path = astar(self.terrain, pose[:2], stop.pose[:2])
            if self.path is None:
                self.skipped |= {i: now + 120 for ids in stop.jobs.values() for i in ids}
                return None
        if stop and self.fleet:
            mine = {i for ids in stop.jobs.values() for i in ids if self.fleet.claim(tracks[i], now)}
            stop.jobs = {a: [i for i in ids if i in mine] for a, ids in stop.jobs.items()}
            stop = stop if mine else None
        return stop

    def _next_item(self, pose, now):
        xy = np.array(pose[:2])
        items = [(np.linalg.norm(t.xy - xy), t) for t in self._wanted(now) if t.remote or not self.crew]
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
        waiting = self.scan_first and len(self.todo)
        if self.crew and not waiting:
            self.stop = self._next_stop(pose, now)
            if self.stop:
                self.goal = "stop"
                self._set(Mode.APPROACH, now)
                return Command()
        item = None if waiting else self._next_item(pose, now)
        if item is not None:
            self.goal, self.path = item.id, None
            self._set(Mode.APPROACH, now)
            return Command()
        while len(self.todo) and np.linalg.norm(self.todo[0] - pose[:2]) < 0.36:   # at least the lookahead
            self.todo, self.path = self.todo[1:], None
        if not len(self.todo):
            if waiting:                                      # scan done: plan the first stop in the next step
                return Command()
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
        if self.stop:
            if self.path is not None and np.linalg.norm(self.path[-1] - pose[:2]) < 0.2:
                self.path = None
            cmd = go_to(pose, self.stop.pose, self.speed) if self.path is None else \
                follow(pose, self.path, 0.6 * self.speed, lookahead=0.2)
            if cmd is None:
                self.looks, self.look_frames = {}, 0
                self._set(Mode.LOOK, now)
            elif now - self.started > 60:
                self._give_up(now + 120)
                self._set(Mode.SEARCH, now)
            return cmd or Command()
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

    def _give_up(self, until):
        """Leave the current goal alone for a while."""
        for i in [i for ids in self.stop.jobs.values() for i in ids] if self.stop else [self.goal]:
            self.skipped[i] = until
        self.stop = None

    def _reachable(self, track, xy, rear=False) -> bool:
        if self.stop:
            return crew_for(**self.crew).can_reach(self._kind(track), xy)
        return self.reach.in_rear(track.label, xy) if rear else self.reach.in_front(track.label, xy)

    def _judge(self, targets) -> list[GraspTarget]:
        """Add p_trash, and drop what is not worth an arm's time."""
        if self.trust is None:
            return [replace(t, p_trash=t.confidence) for t in targets]
        out = []
        for t in targets:
            p = self.trust.p_mast(t.confidence)
            verdict = self.trust.verdict(p, label=t.label)
            if verdict != Verdict.LEAVE:
                out.append(replace(t, p_trash=p, look_first=verdict == Verdict.LOOK))
                continue
            self.left.add(t.id)
            if self.log and self.last and self.last[1] and not t.from_memory:
                self.log.left(self.last[0], self._detection_of(t), self.last[1], t.stamp)
        return out

    def _detection_of(self, t: GraspTarget):
        px = self.cam.project(np.array(t.position))[0][0]
        return min(self.last[1], key=lambda d: np.linalg.norm(d.centre - px))

    def _look(self, pose, seen, now) -> GraspBatch | None:
        """Gather several views while stopped, for every item in front of the arms. `seen` pairs this frame's map
        tracks with their targets. Items beside the rear arms come from the map, marked `from_memory`."""
        self.look_frames += 1
        for track, target in seen:
            if track.open and track.label not in AVOID and track.id not in self.left and track.id not in self.pending \
                    and self._reachable(track, target.position[:2]):
                self.looks.setdefault(track.id, []).append(target)
        done = self.look_frames > self.n_looks if self.stop else len(self.looks.get(self.goal, ())) >= self.n_looks
        if not done and self.look_frames <= 3 * self.n_looks:
            return None
        need = (self.n_looks + 1) // 2
        ready = [replace(combine(v), id=i, stamp=now, label=self.map.tracks[i].label) for i, v in self.looks.items()
                 if len(v) >= need and self.map.tracks[i].open
                 and (self.fleet is None or self.fleet.claim(self.map.tracks[i], now))]
        have = {t.id for t in ready}
        if ready or self.stop:
            for t in self._wanted(now):
                if t.target and not t.remote and t.id not in have and self._fresh(t) and self._reachable(t, to_base(pose, t.xy), rear=True) \
                        and not (self.stop and self.visible(to_base(pose, t.xy)[None])[0]) \
                        and (self.fleet is None or self.fleet.claim(t, now)):
                    ready.append(replace(recall(t, pose), id=t.id, stamp=now))
        ready = self._judge(ready)
        if not ready:
            self._give_up(now + 120)
            self._set(Mode.SEARCH, now)
            return None
        if self.stop:
            job = {i: (k, a) for a, ids in self.stop.jobs.items() for k, i in enumerate(ids)}
            ready = [replace(t, arm=job.get(t.id, (0, ""))[1]) for t in sorted(ready, key=lambda t: job.get(t.id, (99, ""))[0])]
            leave = now + self.stop.work
            self.arm_busy = {a: leave + b for a, b in self.stop.busy.items()}
            self.crew["fitted"] = self.stop.grippers
        self.stop = None
        self.pending |= {t.id: t for t in ready}
        self._set(Mode.GRASP, now)
        return GraspBatch(f"{self.map.name}-{now:.3f}", now, ready)

    def _to_map(self, odom) -> np.ndarray:
        return np.append(to_map(self.shift, odom[:2]), wrap(self.shift[2] + odom[2]))

    def _fix(self, odom, pose):
        """Keep the correction that takes `odom` to `pose`."""
        turn = wrap(pose[2] - odom[2])
        self.shift = np.append(pose[:2] - to_map((0, 0, turn), odom[:2]), turn)

    def step(self, image, depth, pose, now: float) -> Step:
        """`pose` is the rover by its odometry: x, y, heading. Litter seen before corrects its drift."""
        odom, pose = np.array(pose, float), self._to_map(pose)
        if self.before is not None:
            self.travel += float(np.hypot(*(odom - self.before)[:2]) + 0.3 * abs(wrap(odom[2] - self.before[2])))
        self.before = odom
        if self.mode == Mode.GRASP:           # never drive or map while an arm may be moving
            return Step()
        dets = [d for d in self.detect(image) if not on_rover(self.cam, depth, d)]
        targets = [find_filter(self.cam, image, d, localize(self.cam, d, depth, now)) for d in dets]
        targets = [t for t in targets if plausible(t) and np.hypot(*t.position[:2]) < self.sight]
        self.last = image, dets
        if self.log:
            self.log.frame(image, dets, now)
        pose = self.map.align(pose, targets)
        self._fix(odom, pose)
        if depth is not None:
            self.terrain.update(self.cam, depth, pose)
        seen = self.map.observe(pose, targets, self.visible, now, self.travel)
        self.terrain.avoid |= {t.id: (*t.xy, 0.5 * g.length + 0.03) for t, g in seen if t.label in AVOID}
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
            self._give_up(now + 20)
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
        if target.from_memory and r.outcome == Outcome.MISSED and r.target_id in self.map.tracks:
            self.map.tracks[r.target_id].seen_at = -np.inf           # look again before the next try
        if self.log and self.last and self.last[1] and not target.from_memory:
            self.log.grasp(self.last[0], self._detection_of(target), r.outcome, self.last[1], r.stamp)
        if r.outcome == Outcome.UNREACHABLE:
            self.skipped[r.target_id] = r.stamp + 120
        if not self.pending and self.mode == Mode.GRASP:
            self._set(Mode.SEARCH, r.stamp)

    def on_arms_clear(self, stamp: float):
        """Called by the arms once none is at the ground. The rover may drive on while they empty their grippers."""
        if self.mode == Mode.GRASP:
            self._set(Mode.SEARCH, stamp)
