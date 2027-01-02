"""Guide a tool down onto a butt with the tip camera. Pictures and joint positions in, small joint moves out.

    picker = Picker(hand_camera, kinematics, start=(x, y, yaw))        # where the body camera saw the butt
    result = run(picker, take_picture, servos, recorder)               # or call picker.step yourself, once per picture

Knows nothing about the servo bus, the camera driver or any simulation: those come in through `Servos`, `take_picture` and `Kinematics`.
"""
from __future__ import annotations

import json
import time
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import Callable, Iterator, Protocol

import cv2
import numpy as np

from .butt_check import Answer, Limits
from .outline import Follow, filter_part, find
from .servo import Glide, HandCamera, Look


class Servos(Protocol):
    """The only thing the code for the real servos has to provide. Radians, joint order as in `Kinematics`."""

    def read(self) -> np.ndarray: ...
    def write(self, q: np.ndarray) -> None: ...


class Kinematics(Protocol):
    """Tool pointing straight down. x, y in the arm's ground frame, height of the closed tips above the ground, heading of the hand."""

    def solve(self, x: float, y: float, height: float, yaw: float) -> np.ndarray: ...
    def forward(self, q: np.ndarray) -> tuple[float, float, float, float]: ...


class ArmKinematics:
    """`Kinematics` for an arm and gripper of the `rover_arms` package. Import that package yourself and pass the objects in."""

    def __init__(self, arm, gripper, solve, ground: float):
        """solve: rover_arms.ik.solve. ground: z of the ground in the arm's frame."""
        self.arm, self.tool, self._solve, self.ground = arm, gripper, solve, ground

    def solve(self, x, y, height, yaw):
        turret = np.arctan2(y - self.arm.mount[1], x - self.arm.mount[0])
        return np.array(list(self._solve(self.arm, (x, y, self.ground + height), np.pi / 2, turret - yaw, self.tool).values()))

    def forward(self, q):
        t, a, b, w, roll = q
        m, l = self.arm.mount, self.arm.tool(self.tool)
        r = self.arm.upper * np.cos(a) + self.arm.fore * np.cos(a + b) + l * np.cos(a + b + w)
        z = m[2] + self.arm.h_shoulder - self.arm.upper * np.sin(a) - self.arm.fore * np.sin(a + b) - l * np.sin(a + b + w)
        return m[0] + r * np.cos(t), m[1] + r * np.sin(t), z - self.ground, t - roll


class State(str, Enum):
    FIND = "find"                    # standing still above the expected place
    DOWN = "down"
    LANDED = "landed"                # on the ground: no sideways moves, waiting for a picture that shows it
    MOVE = "move"                    # one look: correcting once, then waiting until the joints have stopped
    LIFT = "lift"                    # straight up, because the landing was off
    READY = "ready"                  # aimed. Whether the tool may close is for the pick sequence, which also checks the foot sensor
    GAVE_UP = "gave up"              # lift and try again from another side


@dataclass
class Settings:
    looks: int = 0                   # 0: correct all the way down. n: average n pictures at `height`, correct once and hand over up there
    height: float = 0.030            # m, where it starts; 0.060 for one look
    near: float = 0.004              # m: one look with `controller`: pictures count from this distance to the start on, or once the arm has stopped
    still: float = np.radians(0.3)   # one look: a joint that moves less than this in `rest` seconds has stopped
    rest: float = 0.25               # s
    land: float = 0.003              # m across the butt accepted on the ground: 0.003 for needles with a V guide, 0.002 for jaws
    speed: float = 0.03              # m/s down
    joint_speed: float = 0.6         # rad/s, no joint is told to move faster
    search: float = 0.015            # m, how wrong the start may be
    wander: float = 0.030            # m, further from the start than this is another item
    like: float = 0.35               # lowest likeness that counts as the same butt
    lost: int = 6                    # pictures in a row without the butt
    settle: float = 0.5              # s on the ground before the check; longer than camera delay plus servo lag
    landings: int = 4
    blind: float = 0.0               # m above the ground below which the tool hides the butt, 0.012 for the needles: down without pictures there
    foot: float = 0.0                # m, height of the closed tips at which the foot first touches: 0.0065 for needles with the V guide
    deep: float = 0.010              # m: with a foot sensor, how far above or below the expected ground it may touch
    controller: bool = False         # the servo code itself makes the joints reach small commands: then go by the joint readings
    stuck: float = np.radians(6)     # a joint this far from its command is blocked
    timeout: float = 10.0            # s
    item_height: float = 0.008       # m; the outline is seen at half of it
    size: tuple = (27.0, 8.0)        # mm, butt
    part: str = "filter"             # where to take it: "filter" for needles, "middle" for a tweezer, which would hold only the end otherwise


@dataclass
class Step:
    state: State
    target: np.ndarray               # joint positions to write
    move: np.ndarray                 # the same as a change from the last ones written
    reason: str = ""
    seen: dict = field(default_factory=dict)         # what the picture showed, for the record


class Picker:
    def __init__(self, camera: HandCamera, kinematics: Kinematics, start, settings=Settings(), second_opinion: Callable | None = None,
                 check: Callable | None = None, before: float | None = None, limits=Limits()):
        """start: x, y, yaw of the butt as the body camera gave it. Bring the tool to `first()` and let it rest before the first step.
        second_opinion(image, px, px_per_mm) -> corners or None: for example the litter detector, asked when the outline is unclear.
        check: a `butt_check.ButtCheck`. Then it gives up on what is not a butt, and when unsure, with `reason` Answer.UNSURE. In that case look again
        from the other side (yaw + 180 deg) with a new Picker, and pass this one's `score` as `before`."""
        self.cam, self.arm, self.set, self.ask = camera, kinematics, settings, second_opinion
        self.check, self.before, self.limits = check, before, limits
        self.score = None                              # how much the first picture looks like a butt
        self.start = np.array(start, float)
        self.state, self.reason = State.FIND, ""
        self.glide = Glide(self.start[:2], self.start[2], settings.height, speed=settings.speed, gate=settings.land,
                           hold=max(0.003, settings.blind + 0.001 * (settings.blind > 0)))
        self.told = self.first()
        self.written = [(-np.inf, self.told)]          # (time, joints) told in the last second
        self.item = None                               # where the butt is, in the frame of the commands
        self.follow, self.at, self.lost, self.tries = None, None, 0, 0
        self.pose = None
        self.found, self.goal, self.readings = [], None, []      # one look: places of the butt, where to go, joints since the last order
        self.floor = 0.0                               # m, where the foot found the ground, against the expected height
        self.item_yaw, self.born, self.last, self.down_since, self.made_at = 0.0, None, None, None, 0.0

    def first(self) -> np.ndarray:
        return self.arm.solve(*self.start[:2], self.set.height, self.start[2])

    def step(self, image, joints, taken: float, now: float, pressed: bool | None = None) -> Step:
        """One picture, the joint positions read when it was taken, when that was, and the time now (s, same clock).
        pressed: does the foot feel the ground now? Without a foot sensor leave it None: then the commanded height decides."""
        joints = np.asarray(joints, float)
        if self.born is None:
            self.born = self.last = now
        if self.state in (State.READY, State.GAVE_UP):
            return self._same()
        if now - self.born > self.set.timeout:
            return self._stop("took too long")
        if np.abs(joints - self._told_at(taken)).max() > self.set.stuck:
            return self._stop("a joint does not follow: blocked or overloaded")
        dt, self.last = min(max(now - self.last, 0.0), 0.2), now
        x, y, _, head = self.arm.forward(joints)
        self.pose = (np.array([x, y]), head) if self.set.controller else None
        self.glide.low = 0.0 if pressed is None else -self.set.deep
        height = max(self.arm.forward(joints)[2] - self.floor, 0.0)
        yaw = self._heading(taken)
        if self.set.looks and self.goal is None and self._coming(joints, taken):
            return self._same({"waiting": True})
        hidden = self.follow is not None and height < self.set.blind
        look, seen = (None, {"hidden": True}) if hidden else \
            self._find(image, height, yaw) if self.follow is None else self._track(image, height, yaw, taken)
        self.lost = 0 if look or hidden else self.lost + 1
        if self.lost >= self.set.lost:
            return self._stop("butt not found" if self.follow is None else "butt lost", seen)
        if self.follow is None:
            return self._same(seen)
        if "butt" in seen and (answer := self.limits.answer(self.score, self.before)) != Answer.YES:
            return self._stop(answer.value, seen)
        if not self.glide.sent:                                      # the first picture was taken at the start pose
            self.glide.sent = [(taken, self.start[:2].copy(), self.start[2])]
        self.state = State.DOWN if self.state == State.FIND else self.state
        if self.set.looks:
            return self._once(look, seen, joints, taken, dt)
        was = self.glide.mode
        if pressed and was == "down":
            x, y, z, head = self.arm.forward(self.told)              # drop what is still to be moved sideways
            since = z - self.arm.forward(self._told_at(taken))[2]    # the joints are as old as the picture, and the hand was still going down
            touch = self.arm.forward(joints)[2] + since - self.set.foot - self.floor          # how much higher the ground is than thought
            if touch > self.set.deep:
                return self._stop("touched something above the ground", seen)
            self.floor += touch
            self.glide.xy, self.glide.yaw, self.glide.h = np.array([x, y]), head, z - self.floor
        xy, head, h, ground = self.glide.step(now, dt, look, taken, pressed, height, self.pose)
        if np.hypot(*(xy - self.start[:2])) > self.set.wander:
            return self._stop("too far from where the butt should be", seen)
        if self.state == State.LIFT and self.glide.mode == "down":
            self.state = State.DOWN
        if pressed is False and h <= self.glide.low:
            return self._stop("the foot never felt the ground", seen)
        if ground:
            self.state, self.down_since = State.LANDED, now if self.down_since is None else self.down_since
            if now - self.down_since > self.set.settle and pressed is not False and (look or hidden):
                across = float(np.median(self.glide.off or [np.inf]))    # when hidden: as the last pictures showed it
                seen["across"] = across
                if abs(across) < self.set.land:
                    self.state = State.READY
                    return self._same(seen)
                self.tries += 1
                if self.tries >= self.set.landings:
                    return self._stop("landing keeps shifting the tool", seen)
                self.glide.lift()
                self.state, self.down_since = State.LIFT, None
        try:
            goal = self.arm.solve(*xy, h + self.floor, head)
        except ValueError as e:
            return self._stop(f"out of reach: {e}", seen)
        return self._go(goal, dt, seen)

    def _coming(self, joints, taken) -> bool:
        """Still moving towards the start, and not near it yet. From there the hand may hide the butt."""
        self.readings = [r for r in self.readings if r[0] > taken - self.set.rest - 0.1] + [(taken, joints)]
        if self.pose is None or np.hypot(*(self.pose[0] - self.start[:2])) < self.set.near:
            return False
        old = [q for t, q in self.readings if t <= taken - 0.1]
        return not old or np.abs(joints - old[-1]).max() > self.set.still / 3

    def _once(self, look, seen, joints, taken, dt) -> Step:
        """Average, correct once, wait for the joints. The way down is the pick sequence's."""
        if self.goal is None:
            self.state = State.FIND
            if look:
                _, xy, yaw = self._sent(taken)
                c, s = np.cos(yaw), np.sin(yaw)
                self.found.append([*(xy + [c * look.xy[0] - s * look.xy[1], s * look.xy[0] + c * look.xy[1]]), look.yaw, yaw])
            if len(self.found) < self.set.looks:
                return self._same(seen)
            self.readings = []
            x, y, turn, yaw = np.median(self.found, axis=0)
            if np.hypot(*(np.array([x, y]) - self.start[:2])) > self.set.wander:
                return self._stop("too far from where the butt should be", seen)
            try:
                self.goal = self.arm.solve(x, y, self.set.height, yaw + turn)
            except ValueError as e:
                return self._stop(f"out of reach: {e}", seen)
            seen["spread"] = np.ptp(np.array(self.found)[:, :2], axis=0).round(5).tolist()
        self.state = State.MOVE
        if np.abs(self.goal - self.told).max() > 1e-9:
            self.glide.sent = self.glide.sent[-1:]
            step = self._go(self.goal, dt, seen)
            x, y, _, yaw = self.arm.forward(self.told)
            self.glide.sent.append((self.last, np.array([x, y]), yaw))
            return step
        self.readings = [r for r in self.readings if r[0] > taken - self.set.rest - 0.1] + [(taken, joints)]
        recent = [q for t, q in self.readings if t > self.written[-1][0]]
        since = taken - max(self.written[-1][0], self.readings[0][0])
        if since >= self.set.rest and len(recent) > 2 and np.ptp(recent, axis=0).max() < self.set.still:
            self.state = State.READY
            if look:                                                 # only for the record: how far off it still looks
                seen["left"] = np.round(look.xy, 5).tolist()
        return self._same(seen)

    # what the picture shows

    def _scale(self, h) -> tuple[np.ndarray, float]:
        """Pixel where the tool will meet the middle of the butt, and pixels per mm there."""
        z = self.set.item_height / 2 - h
        p = self.cam.to_pixel([[0, 0, z], [0.001, 0, z], [0, 0.001, z]])
        return p[0], float(np.linalg.norm(p[1:] - p[0], axis=1).mean())

    def _ground(self, px, h) -> np.ndarray:
        return self.cam.to_ground(px, h - self.set.item_height / 2)

    def _find(self, image, h, yaw):
        middle, mm = self._scale(h)
        if self.pose:                                                # the arm is still on its way: look where the butt should be by now
            d, c, s = self.start[:2] - self.pose[0], np.cos(yaw), np.sin(yaw)
            middle = self.cam.to_pixel([[c * d[0] + s * d[1], c * d[1] - s * d[0], self.set.item_height / 2 - h]])[0]
        o = find(image, middle, mm, self.set.size, 1000 * self.set.search, hand=self.cam.hand)
        corners = None if o is None else cv2.boxPoints((tuple(map(float, o.centre)), (o.length, o.width), float(np.degrees(o.yaw))))
        seen = dict(outline=None if o is None else round(o.score, 3))
        if (o is None or o.score < 0.2) and self.ask:
            other = self.ask(image, middle, mm)
            corners = corners if other is None else np.asarray(other, float)
            seen["second"] = other is not None
        if corners is None:
            return None, seen
        if self.check:
            e = corners[1] - corners[0] if np.linalg.norm(corners[1] - corners[0]) > np.linalg.norm(corners[2] - corners[1]) else corners[2] - corners[1]
            self.score = self.check(image, corners.mean(0), float(np.arctan2(e[1], e[0])), mm, self.cam.hand)
            seen["butt"] = round(self.score, 2)
        part = filter_part(image, corners, self.cam.hand)
        long_first = np.linalg.norm(corners[1] - corners[0]) > np.linalg.norm(corners[2] - corners[1])
        a, b = ((corners[0] + corners[3]) / 2, (corners[1] + corners[2]) / 2) if long_first else \
            ((corners[0] + corners[1]) / 2, (corners[2] + corners[3]) / 2)
        self.at = a + (part.at if self.set.part == "filter" else 0.5) * (b - a)
        ga, gb, aim = self._ground(np.array([a, b, self.at]), h)
        self.item_yaw = yaw + np.arctan2(*(gb - ga)[::-1])
        self.follow, self.made_at = Follow(image, self.at, mm, hand=self.cam.hand), yaw
        seen |= dict(px=self.at.round(1).tolist(), filter=part.sure, length=round(1000 * float(np.linalg.norm(gb - ga)), 1))
        return self._as_look(aim, yaw), seen

    def _track(self, image, h, yaw, taken):
        middle, mm = self._scale(h)
        at, like = self.follow.update(image, self._guess(h, taken, yaw), mm)
        seen = dict(px=at.round(1).tolist(), like=round(like, 3))
        if like < self.set.like:
            return None, seen
        self.at = at
        xy = self._ground([at], h)[0]
        c, s = np.cos(yaw), np.sin(yaw)
        self.item = self._told_xy(taken) + [c * xy[0] - s * xy[1], s * xy[0] + c * xy[1]]
        if abs(yaw - self.made_at) > np.radians(8):                  # the hand has turned: refresh the picture to compare with
            self.follow, self.made_at = Follow(image, at, mm, hand=self.cam.hand), yaw
        return self._as_look(xy, yaw), seen

    def _guess(self, h, taken, yaw):
        """Where the butt should now be in the picture, from its last place and the moves since."""
        if self.item is None:
            return self.at
        d = self.item - self._told_xy(taken)
        c, s = np.cos(yaw), np.sin(yaw)
        return self.cam.to_pixel([[c * d[0] + s * d[1], c * d[1] - s * d[0], self.set.item_height / 2 - h]])[0]

    def _as_look(self, xy, yaw) -> Look:
        turn = (self.item_yaw - yaw + np.pi / 2) % np.pi - np.pi / 2
        return Look(np.asarray(xy, float), float(turn))

    # what the arm was told

    def _sent(self, t):
        if self.pose:
            return t, *self.pose
        return min(self.glide.sent, key=lambda s: abs(s[0] - t), default=(0.0, self.start[:2], self.start[2]))

    def _told_xy(self, t):
        return np.asarray(self._sent(t)[1], float)

    def _heading(self, t):
        return float(self._sent(t)[2])

    def _told_at(self, t):
        return min(self.written, key=lambda w: abs(w[0] - t))[1]

    def _go(self, goal, dt, seen) -> Step:
        most = self.set.joint_speed * max(dt, 1e-3)
        move = np.clip(goal - self.told, -most, most)
        self.told = self.told + move
        self.written = ([w for w in self.written if w[0] > self.last - 1.0] or self.written[-1:]) + [(self.last, self.told.copy())]
        return Step(self.state, self.told.copy(), move, "", seen)

    def _same(self, seen=None) -> Step:
        return Step(self.state, self.told.copy(), np.zeros_like(self.told), self.reason, seen or {})

    def _stop(self, why, seen=None) -> Step:
        self.state, self.reason = State.GAVE_UP, why
        return self._same(seen)


class Recorder:
    """One folder per pick: every picture, the joints read, the move ordered and what was seen. `replay` runs it again."""

    def __init__(self, folder, quality=92, **about):
        self.folder, self.quality, self.n = Path(folder), quality, 0
        self.folder.mkdir(parents=True, exist_ok=False)
        (self.folder / "about.json").write_text(json.dumps(about, default=_plain, indent=1))
        self.file = open(self.folder / "steps.jsonl", "w")

    def add(self, image, joints, taken, now, step: Step, pressed: bool | None = None):
        cv2.imwrite(str(self.folder / f"{self.n:04d}.jpg"), image, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        row = dict(n=self.n, taken=taken, now=now, joints=joints, state=step.state.value, target=step.target, move=step.move,
                   reason=step.reason, seen=step.seen, pressed=pressed)
        self.file.write(json.dumps(row, default=_plain) + "\n")
        self.file.flush()                                            # a crash must not lose the pick
        self.n += 1

    def close(self):
        self.file.close()


def _plain(v):
    if isinstance(v, np.ndarray):
        return v.tolist()
    return v.item() if isinstance(v, np.generic) else vars(v)


def replay(folder, picker: Picker) -> Iterator[tuple[dict, Step]]:
    """Recorded rows with what `picker` decides now, for the same pictures and joints. Give it changed settings to test a fix.

    After the first different move the pictures no longer fit the moves, so only the first difference is proof.
    """
    for line in open(Path(folder) / "steps.jsonl"):
        row = json.loads(line)
        image = cv2.imread(str(Path(folder) / f"{row['n']:04d}.jpg"))
        yield row, picker.step(image, row["joints"], row["taken"], row["now"], row.get("pressed"))


def run(picker: Picker, take_picture: Callable[[], tuple[np.ndarray, float]], servos: Servos, recorder: Recorder | None = None,
        clock: Callable[[], float] = time.monotonic, foot: Callable[[], bool] | None = None) -> Step:
    """Until the tool is aimed or the picker gives up. take_picture() -> newest picture and when it was taken, by `clock`.
    foot() -> True while the foot feels the ground."""
    readings = []
    while True:
        image, taken = take_picture()
        now = clock()
        readings = [r for r in readings if r[0] > now - 1.0] + [(now, np.asarray(servos.read(), float))]
        joints = min(readings, key=lambda r: abs(r[0] - taken))[1]
        pressed = None if foot is None else bool(foot())
        step = picker.step(image, joints, taken, now, pressed)
        if step.move.any():
            servos.write(step.target)
        if recorder:
            recorder.add(image, joints, taken, now, step, pressed)
        if step.state in (State.READY, State.GAVE_UP):
            return step
