"""Close the last millimetres with a small colour camera on the hand: look, move by the error, look again.

The camera turns with the jaws, so the point where the jaws close stays at one place in the picture. That place depends only on how
high the tips are above the ground, so it is a line in the picture, measured once (`HandCamera.calibrate`). The item has to come to
the point of that line that belongs to the current height. No joint angle enters the error, so play, bending and a wrong arm
calibration drop out, except for what changes during the last blind movement down.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable

import numpy as np


@dataclass(frozen=True)
class HandCamera:
    """Maps pixels to the ground under the jaws. Hand frame: x ahead (away from the lens), y left, both on the ground, origin where
    the jaws will close, x axis in the plane of lens and tool. `h` is the height of the closed tips above the ground."""
    f: float                         # px
    c: tuple[float, float]           # px
    lens: tuple[float, float, float] = (-0.045, 0.0, 0.100)      # from the closed tips, in the hand frame, z up along the tool
    tilt: float = np.radians(24)     # towards the jaws
    turn: float = 0.0                # about the tool
    lean: float = 0.0                # sideways
    hand: np.ndarray | None = field(default=None, compare=False, repr=False)      # True where the hand covers the picture, see hand_mask

    def _axes(self):
        """Columns: the camera's x (right), y (down) and z (forward) in the hand frame."""
        s, c = np.sin(self.tilt), np.cos(self.tilt)
        R = np.array([[0, -c, s], [-1, 0, 0], [0, -s, -c]], float)
        ct, st, cl, sl = np.cos(self.turn), np.sin(self.turn), np.cos(self.lean), np.sin(self.lean)
        return np.array([[ct, -st, 0], [st, ct, 0], [0, 0, 1]]) @ np.array([[1, 0, 0], [0, cl, -sl], [0, sl, cl]]) @ R

    def to_ground(self, px, h) -> np.ndarray:
        """Where pixels meet the ground, with the tips `h` above it."""
        ray = np.column_stack([(np.atleast_2d(px) - self.c) / self.f, np.ones(len(np.atleast_2d(px)))]) @ self._axes().T
        t = np.array(self.lens)
        return t[:2] + ray[:, :2] * (-(t[2] + h) / ray[:, 2])[:, None]

    def to_pixel(self, xyz) -> np.ndarray:
        """Pixels of points given in the hand frame, z up from the closed tips."""
        q = (np.atleast_2d(xyz) - self.lens) @ self._axes()
        return q[:, :2] / q[:, 2:] * self.f + self.c

    def calibrate(self, px, h) -> "HandCamera":
        """Fit the mounting to a mark that the closed jaws touched, seen from several heights `h` straight above it.

        Only tilt, turn and lean are fitted: an error of 1 mm in the lens position looks almost the same as a small turn.
        """
        from dataclasses import replace
        px, h = np.asarray(px, float), np.asarray(h, float)
        p = np.array([self.tilt, self.turn, self.lean])

        def miss(p):
            cam = replace(self, tilt=p[0], turn=p[1], lean=p[2])
            return (cam.to_pixel(np.column_stack([np.zeros((len(h), 2)), -h])) - px).ravel()
        for _ in range(20):
            r = miss(p)
            J = np.column_stack([(miss(p + d) - r) / 1e-5 for d in np.eye(3) * 1e-5])
            step = np.linalg.lstsq(np.vstack([J, np.eye(3)]), np.append(-r, np.zeros(3)), rcond=None)[0]
            p = p + step
            if np.abs(step).max() < 1e-7:
                break
        return replace(self, tilt=float(p[0]), turn=float(p[1]), lean=float(p[2]))


@dataclass
class Look:
    """One picture, turned into what the hand must do. None if the item isn't in it."""
    xy: np.ndarray                   # item in the hand frame, m
    yaw: float                       # its long axis against the hand's x axis, rad


@dataclass
class Aim:
    ok: bool                         # the jaws may go down
    move: np.ndarray                 # left to correct, hand frame, m
    turn: float
    looks: int
    reason: str = ""
    errors: list = field(default_factory=list)


def centre(look: Callable[[], Look | None], move: Callable[[np.ndarray, float], None], tol=0.0015, tol_yaw=np.radians(6),
           max_moves=6, limit=0.03, pictures=3, gain=1.0) -> Aim:
    """Look and move until the item lies where the jaws will close.

    look: a fresh picture with the arm at rest. move(xy, turn): shift and turn the hand by this much, in the hand frame, at constant height.
    tol: across the jaws; along them twice as much is fine. limit: total shift allowed; further off it is probably another item.
    Moves add up, so a servo that ignores small steps gets a larger one each time until it follows.
    """
    total, errors, looks = np.zeros(2), [], 0
    for k in range(max_moves + 1):
        seen = []
        for _ in range(3 * pictures):                  # a missed detection costs a few more pictures, not the item
            looks += 1
            if s := look():
                seen.append(s)
                if len(seen) == pictures:
                    break
        else:
            return Aim(False, np.zeros(2), 0.0, looks, "item not in view", errors)
        xy = np.median([s.xy for s in seen], axis=0)
        yaw = float(np.angle(np.mean(np.exp(2j * np.array([s.yaw for s in seen])))) / 2)
        errors.append(float(np.hypot(*xy)))
        if np.hypot(xy[0] / 2, xy[1]) < tol and abs(yaw) < tol_yaw:
            return Aim(True, xy, yaw, looks, "", errors)
        if np.hypot(*(total + xy)) > limit:
            return Aim(False, xy, yaw, looks, "too far from where the item should be", errors)
        if k == max_moves:
            break
        move(gain * xy, gain * yaw)
        total += gain * xy
    return Aim(False, xy, yaw, looks, "does not settle", errors)


def guide(look, move, lower: Callable[[float], None], heights=(0.03, 0.003), tols=(0.004, 0.0015), landed=0.0025, tries=4, **kw) -> Aim:
    """Centre at each height in turn, with open jaws, then touch down and look once more. At the last height the jaws already stand on
    both sides of a butt. If landing shifted them by more than `landed` across, lift, centre and land again, up to `tries` times.
    lower(h): bring the tips to this height; 0 is the ground, found by the sprung tips."""
    looks, errors = 0, []
    for h, tol in [*zip(heights, tols)] + [(heights[-1], tols[-1])] * (tries - 1):
        lower(h)
        aim = centre(look, move, tol=tol, **kw)
        looks, errors = looks + aim.looks, errors + aim.errors
        if not aim.ok:
            break
        if h == heights[-1]:
            lower(0.0)
            aim = centre(look, move, tol=landed, max_moves=0, **kw)
            looks, errors = looks + aim.looks, errors + aim.errors
            if aim.ok or aim.reason != "does not settle":
                break
    aim.looks, aim.errors = looks, errors
    return aim


class Glide:
    """Corrects while the jaws go down, without stopping. One call of `step` per picture.

    A picture is old when its result arrives. So the item is placed relative to where the hand was *told* to be when the picture was taken,
    and the next command goes there. What the arm does not follow, because of play or a dead band, shows up again and adds to the command.
    A controller that makes the joints reach their commands would then correct the same error twice. If one runs, pass `pose`, where the
    joint readings say the hand was: the item is placed relative to that, and only what the readings cannot see (play, calibration) is left.

    Once the foot touches the ground it makes no sideways move, or the tool would drag the item along. `lift` goes straight up first,
    and corrections start again when the foot is clear of the ground.
    """

    def __init__(self, xy, yaw, height, speed=0.03, gain=0.5, gate=0.002, hold=0.003, rest=0.0007, low=0.0):
        """xy, yaw, height: the command at the start, in the arm's ground frame. gate: error across the jaws allowed for going below `hold`.
        rest: error small enough to leave alone. low: lowest command; below 0 with a foot sensor, which then ends the way down."""
        self.xy, self.yaw, self.h = np.array(xy, float), float(yaw), float(height)
        self.speed, self.gain, self.gate, self.hold, self.rest, self.low = speed, gain, gate, hold, rest, low
        self.sent: list[tuple] = []
        self.off: list[float] = []                       # last errors across the jaws
        self.blank = 0.0                                 # s without a usable picture
        self.mode, self.free = "down", -np.inf           # down, foot (on the ground) or lift; time since when sideways moves are allowed

    def lift(self):
        self.mode, self.off = "lift", []

    def step(self, now: float, dt: float, seen: Look | None, taken: float, pressed: bool | None = None, height: float | None = None,
             pose: tuple | None = None):
        """seen: result of the picture taken at time `taken`. pressed: the foot sensor now, None without one. height: as measured.
        pose: ((x, y), yaw) by the joint readings at `taken`, only with a controller below.
        Returns the command (xy, yaw, height) and True while on the ground."""
        height = self.h if height is None else height
        if self.mode == "down" and (self.h <= self.low if pressed is None else pressed):
            self.mode = "foot"
        elif self.mode == "lift":
            self.h += self.speed * dt
            if height >= self.hold and not pressed:
                self.mode, self.free = "down", now
        if seen is not None and self.sent and self.mode != "lift" and taken >= self.free:
            xy, yaw = pose or min(self.sent, key=lambda s: abs(s[0] - taken))[1:]
            c, s = np.cos(yaw), np.sin(yaw)
            goal = xy + [c * seen.xy[0] - s * seen.xy[1], s * seen.xy[0] + c * seen.xy[1]]
            turn = (yaw + seen.yaw - self.yaw + np.pi / 2) % np.pi - np.pi / 2
            if self.mode == "down" and np.hypot(seen.xy[0] / 2, seen.xy[1]) > self.rest:        # no corrections for noise
                self.xy = self.xy + self.gain * (goal - self.xy)
                self.yaw += 0.3 * turn
            self.off = [*self.off[-2:], float(seen.xy[1])]
        self.blank = 0.0 if seen is not None else self.blank + dt
        if self.mode == "down":
            good = len(self.off) == 3 and max(map(abs, self.off)) < self.gate
            if self.blank > 0.3 and not good and self.h < self.hold + 0.010:       # waiting too low to see it: up until it shows again
                self.h += self.speed * dt
            elif self.h > self.hold or good:
                self.h = max(self.low if good else self.hold, self.h - self.speed * dt)
        elif self.mode == "foot" and pressed is False:                                          # it lost the ground: straight down only
            self.h = max(self.low, self.h - self.speed * dt)
        self.sent = [s for s in self.sent if s[0] > now - 1.0] + [(now, self.xy.copy(), self.yaw)]
        return self.xy, self.yaw, self.h, self.mode == "foot"
